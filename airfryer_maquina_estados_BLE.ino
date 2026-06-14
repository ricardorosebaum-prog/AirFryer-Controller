// =====================================================
// AIRFRYER INTELIGENTE - ESP32-WROOM-32 (30 PINOS)
// Máquina de Estados + FreeRTOS + Controle PI (TPC)
// =====================================================
//
// ---------------- OLED SSD1306 ----------------
// VCC -> 3V3 | GND -> GND
// SDA -> GPIO 21 | SCL -> GPIO 22
//
// ---------------- MAX6675 ----------------
// VCC -> 3V3 | GND -> GND
// SO -> GPIO 19 | CS -> GPIO 5 | SCK -> GPIO 18
//
// ---------------- TECLADO 4x3 ----------------
// R1->13  R2->12  R3->14  R4->27
// C1->26  C2->25  C3->33
//
// ---------------- BUZZER ----------------
// Sinal -> GPIO 32 | GND -> GND
//
// ---------------- ESC 30A ----------------
// Sinal PWM -> GPIO 15 | GND ESC -> GND ESP32
//
// ---------------- SSR-40DA (zero-cross) ----------------
// SSR + -> GPIO 4 | SSR - -> GND
// Controle: Time Proportional Control (TPC)
// Janela: 2000ms | Resolução: ~120 níveis (60Hz)
//
// ---------------- BLUETOOTH LE (controle remoto) ----------------
// Servidor BLE "Airfryer-BLE" com perfil Nordic UART Service (NUS).
// Use um app de terminal/macros BLE (ex.: "Serial Bluetooth
// Terminal") para enviar os mesmos caracteres do teclado:
//   '1' +5°C  '7' -5°C  '3' +1min  '9' -1min  '#' OK  '*' Cancela
// =====================================================

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include <max6675.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Keypad.h>
#include <ESP32Servo.h>

// ---- Bluetooth Low Energy (controle remoto via app) ----
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// =====================================================
// PARÂMETROS DO CONTROLADOR PI
// =====================================================
// O SSR-40DA é zero-cross: não suporta PWM rápido.
// Usamos TPC (Time Proportional Control):
//   - Janela fixa de JANELA_TPC_MS milissegundos
//   - Saída PI (0.0–1.0) define fração do tempo ligado
//   - Ex: saída=0.6 → relé liga por 1200ms, desliga 800ms
//
// Para tunar no hardware:
//   1. Comece com Ki=0, aumente Kp até oscilar levemente
//   2. Reduza Kp para ~60% desse valor
//   3. Aumente Ki lentamente até o erro estacionário sumir

#define KP_INICIAL 0.015f
#define KI_INICIAL 0.00f
#define JANELA_TPC_MS   500   // Janela TPC em ms (múltiplo de 16.7ms p/ 60Hz)
#define TS_PI_MS         500    // Período de amostragem do PI (ms) = Ts

// =====================================================
// PARÂMETROS DAS TASKS FREERTOS
// =====================================================

#define PERIODO_SENSOR_MS   500   // Leitura do MAX6675 (limite: ~250ms mínimo)
#define PERIODO_PI_MS       500   // Igual ao sensor: PI roda com nova leitura
#define PERIODO_RELE_MS     100   // Granularidade do TPC dentro da janela
#define PERIODO_DISPLAY_MS  500   // Atualização do OLED
#define PERIODO_TECLADO_MS   50   // Polling do teclado

// =====================================================
// MÁQUINA DE ESTADOS — ESTADOS
// =====================================================

#define NUM_ESTADOS 4
#define NUM_EVENTOS 7

enum {
    SELECAO,         // Usuário ajusta temperatura e tempo
    PRE_AQUECIMENTO, // Motor + resistência ligados, PI ligado a 100%, aguarda T° alvo
    CRONOMETRO,      // T° atingida, PI em controle, cronômetro decrescente
    PRONTO           // Tempo esgotado, tudo desligado
};

// =====================================================
// MÁQUINA DE ESTADOS — EVENTOS
// =====================================================

enum {
    EVT_INCREMENTA_TEMPO,  // Tecla 3: +1 min no set t
    EVT_DECREMENTA_TEMPO,  // Tecla 9: -1 min no set t
    EVT_INCREMENTA_TEMP,   // Tecla 1: +5°C no set T°
    EVT_DECREMENTA_TEMP,   // Tecla 7: -5°C no set T°
    EVT_CONFIRMAR,         // Tecla #: confirma e avança
    EVT_CANCELAR,          // Tecla *: cancela e volta à Seleção
    EVT_TEMP_ATINGIDA      // Sensor: T° atual >= set T°
};

// =====================================================
// MÁQUINA DE ESTADOS — AÇÕES
// =====================================================

enum {
    NENHUMA_ACAO,
    A_INC_TEMPO,      // Incrementa set t (+60s)
    A_DEC_TEMPO,      // Decrementa set t (-60s, mín 60s)
    A_INC_TEMP,       // Incrementa set T° (+5°C)
    A_DEC_TEMP,       // Decrementa set T° (-5°C, mín 0°C)
    A_INICIAR,        // Confirma parâmetros, liga motor, inicia PI a 100%
    A_CANCELAR,       // Desliga tudo, reseta PI e flags
    A_INICIAR_CRONO,  // T° atingida: bip, inicia cronômetro, PI assume controle
    A_FINALIZAR       // Tempo esgotado: bip, desliga tudo
};

// =====================================================
// TABELAS DA MÁQUINA DE ESTADOS
// =====================================================

int acaoTabela[NUM_ESTADOS][NUM_EVENTOS];
int proximoEstadoTabela[NUM_ESTADOS][NUM_EVENTOS];

// =====================================================
// HARDWARE — OLED
// =====================================================

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// =====================================================
// HARDWARE — TERMOPAR MAX6675
// =====================================================

const int thermoSO  = 19;
const int thermoCS  =  5;
const int thermoSCK = 18;

MAX6675 termopar(thermoSCK, thermoCS, thermoSO);

// =====================================================
// HARDWARE — BUZZER
// =====================================================

const int buzzerPin = 32;

// =====================================================
// HARDWARE — MOTOR + ESC
// =====================================================

const int escPin    = 15;
const int PWM_MOTOR = 1200;

Servo escMotor;

// =====================================================
// HARDWARE — RELÉ SSR (resistência)
// =====================================================

const int relePin = 4;

// =====================================================
// HARDWARE — TECLADO MATRICIAL 4x3
// =====================================================

const byte LINHAS  = 4;
const byte COLUNAS = 3;

char teclas[LINHAS][COLUNAS] = {
    {'1','2','3'},
    {'4','5','6'},
    {'7','8','9'},
    {'*','0','#'}
};

byte pinosLinhas[LINHAS]   = {13, 12, 14, 27};
byte pinosColunas[COLUNAS] = {26, 25, 33};

Keypad teclado = Keypad(makeKeymap(teclas), pinosLinhas, pinosColunas, LINHAS, COLUNAS);

// =====================================================
// VARIÁVEIS COMPARTILHADAS ENTRE TASKS
// Protegidas por mutex onde há leitura/escrita concorrente
// =====================================================

SemaphoreHandle_t xMutexEstado;      // Protege estadoAtual
SemaphoreHandle_t xMutexPI;          // Protege variáveis do PI e duty
SemaphoreHandle_t xMutexDisplay;     // Protege o OLED (I2C não é thread-safe)
SemaphoreHandle_t xMutexConfig;      // Protege setTemperatura, setTempo, tempTemp, tempoTemp

// Fila: sensor → task PI (temperatura lida)
QueueHandle_t xQueueTemperatura;

// Fila: teclado → máquina de estados (eventos)
QueueHandle_t xQueueEventos;

// ── Estado da máquina ────────────────────────────────
volatile int estadoAtual = SELECAO;

// ── Configuração (editável na Seleção) ───────────────
float setTemperatura = 180.0f;
int   setTempo       = 300;
float tempTemp       = 180.0f;
int   tempoTemp      = 300;

// ── Cronômetro ───────────────────────────────────────
volatile unsigned long tempoInicial     = 0;
volatile bool          alertaInicialFeito = false;

// ── Controlador PI ───────────────────────────────────
float Kp        = KP_INICIAL;
float Ki        = KI_INICIAL;
float integrador = 0.0f;          // Acumulador integral
float dutyPI    = 0.0f;           // Saída do PI: 0.0 a 1.0
bool  piAtivo   = false;          // PI só roda em PRE_AQUECIMENTO e CRONOMETRO

// =====================================================
// PROTÓTIPOS
// =====================================================

void iniciaMaquinaEstados();
void processarEvento(int evento);
void executarAcao(int codigoAcao);
int  mapearTeclaParaEvento(char tecla);

void iniciaBLE();

float calcularPI(float erro, float Ts);
void  resetarPI();

void avisoSonoro();
void ligarMotor();
void desligarMotor();
void telaSelecao();
void telaPreAquecimento(float temperatura);
void telaCronometro(float temperatura, int restante);
void telaFinalizado();

// Tasks FreeRTOS
void vTaskSensor   (void* pvParameters);
void vTaskPI       (void* pvParameters);
void vTaskRele     (void* pvParameters);
void vTaskDisplay  (void* pvParameters);
void vTaskTeclado  (void* pvParameters);

// =====================================================
// CONTROLADOR PI
// =====================================================
//
// Equação discreta (integração por Euler progressivo):
//   e[k]   = setTemperatura - temperatura_atual
//   I[k]   = I[k-1] + Ki * e[k] * Ts
//   u[k]   = Kp * e[k] + I[k]
//   duty   = saturação(u[k], 0.0, 1.0)
//
// Anti-windup: clamping — a integral não cresce além
// dos limites que ainda causariam saturação na saída.
// Isso evita overshoot prolongado no aquecimento inicial.

float calcularPI(float erro, float Ts)
{
    // Termo proporcional
    float proporcional = Kp * erro;

    // Acumula integral (Euler progressivo)
    integrador += Ki * erro * Ts;

    // Anti-windup: clamp da integral
    // Limita a integral para que a saída total não exceda [0, 1]
    float intMax =  1.0f - proporcional;
    float intMin =  0.0f - proporcional;
    if (integrador >  intMax) integrador =  intMax;
    if (integrador <  intMin) integrador =  intMin;

    // Saída total
    float saida = proporcional + integrador;

    // Saturação final da saída
    if (saida > 1.0f) saida = 1.0f;
    if (saida < 0.0f) saida = 0.0f;

    return saida;
}

void resetarPI()
{
    integrador = 0.0f;
    dutyPI     = 0.0f;
}

// =====================================================
// INICIALIZAÇÃO DA TABELA DE ESTADOS
// =====================================================

void iniciaMaquinaEstados()
{
    for (int i = 0; i < NUM_ESTADOS; i++)
        for (int j = 0; j < NUM_EVENTOS; j++) {
            acaoTabela[i][j]          = NENHUMA_ACAO;
            proximoEstadoTabela[i][j] = i;
        }

    // ── SELECAO ─────────────────────────────────────
    proximoEstadoTabela[SELECAO][EVT_INCREMENTA_TEMPO] = SELECAO;
    acaoTabela         [SELECAO][EVT_INCREMENTA_TEMPO] = A_INC_TEMPO;

    proximoEstadoTabela[SELECAO][EVT_DECREMENTA_TEMPO] = SELECAO;
    acaoTabela         [SELECAO][EVT_DECREMENTA_TEMPO] = A_DEC_TEMPO;

    proximoEstadoTabela[SELECAO][EVT_INCREMENTA_TEMP]  = SELECAO;
    acaoTabela         [SELECAO][EVT_INCREMENTA_TEMP]  = A_INC_TEMP;

    proximoEstadoTabela[SELECAO][EVT_DECREMENTA_TEMP]  = SELECAO;
    acaoTabela         [SELECAO][EVT_DECREMENTA_TEMP]  = A_DEC_TEMP;

    proximoEstadoTabela[SELECAO][EVT_CONFIRMAR]        = PRE_AQUECIMENTO;
    acaoTabela         [SELECAO][EVT_CONFIRMAR]        = A_INICIAR;

    // ── PRE_AQUECIMENTO ──────────────────────────────
    proximoEstadoTabela[PRE_AQUECIMENTO][EVT_CANCELAR]      = SELECAO;
    acaoTabela         [PRE_AQUECIMENTO][EVT_CANCELAR]      = A_CANCELAR;

    proximoEstadoTabela[PRE_AQUECIMENTO][EVT_TEMP_ATINGIDA] = CRONOMETRO;
    acaoTabela         [PRE_AQUECIMENTO][EVT_TEMP_ATINGIDA] = A_INICIAR_CRONO;

    // ── CRONOMETRO ───────────────────────────────────
    proximoEstadoTabela[CRONOMETRO][EVT_CANCELAR]           = SELECAO;
    acaoTabela         [CRONOMETRO][EVT_CANCELAR]           = A_CANCELAR;

    // EVT_TEMPO_ESGOTADO → PRONTO disparado na vTaskPI
    // (baseado em millis, não em tecla)

    // ── PRONTO ───────────────────────────────────────
    proximoEstadoTabela[PRONTO][EVT_CONFIRMAR]              = SELECAO;
    acaoTabela         [PRONTO][EVT_CONFIRMAR]              = A_CANCELAR;
}

// =====================================================
// EXECUÇÃO DAS AÇÕES
// (chamada sempre com xMutexEstado e xMutexPI já tomados
//  pela task que detectou o evento)
// =====================================================

void executarAcao(int codigoAcao)
{
    switch (codigoAcao)
    {
        // ── Ações de configuração (rodam na vTaskTeclado) ──

        case A_INC_TEMPO:
            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            tempoTemp += 60;
            xSemaphoreGive(xMutexConfig);
            Serial.printf("Set t = %d s\n", tempoTemp);
            break;

        case A_DEC_TEMPO:
            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            tempoTemp -= 60;
            if (tempoTemp < 60) tempoTemp = 60;
            xSemaphoreGive(xMutexConfig);
            Serial.printf("Set t = %d s\n", tempoTemp);
            break;

        case A_INC_TEMP:
            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            tempTemp += 5.0f;
            xSemaphoreGive(xMutexConfig);
            Serial.printf("Set T = %.0f C\n", tempTemp);
            break;

        case A_DEC_TEMP:
            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            tempTemp -= 5.0f;
            if (tempTemp < 0.0f) tempTemp = 0.0f;
            xSemaphoreGive(xMutexConfig);
            Serial.printf("Set T = %.0f C\n", tempTemp);
            break;

        // ── Iniciar: SELECAO → PRE_AQUECIMENTO ──────────

        case A_INICIAR:
            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            setTemperatura    = tempTemp;
            setTempo          = tempoTemp;
            xSemaphoreGive(xMutexConfig);

            alertaInicialFeito = false;

            // PI inicia a 100% (duty = 1.0) no pré-aquecimento:
            // resistência ligada continuamente até atingir set T°
            xSemaphoreTake(xMutexPI, portMAX_DELAY);

            resetarPI();
            dutyPI  = 0.0f;
            piAtivo = true;

            xSemaphoreGive(xMutexPI);

            ligarMotor();

            avisoSonoro();
            Serial.printf("Iniciando | Set T=%.0f C | Set t=%d s\n",
                          setTemperatura, setTempo);
            break;

        // ── T° atingida: PRE_AQUECIMENTO → CRONOMETRO ───

        case A_INICIAR_CRONO:
            // PI já está ativo — apenas inicia cronômetro
            // e reseta o integrador para evitar windup acumulado
            // durante o aquecimento a potência máxima
            xSemaphoreTake(xMutexPI, portMAX_DELAY);
            piAtivo = true;
            xSemaphoreGive(xMutexPI);

            tempoInicial = millis();
            avisoSonoro();
            Serial.println("T° atingida — PI assumindo controle, cronometro iniciado");
            break;

        // ── Cancelar: qualquer estado → SELECAO ─────────

        case A_CANCELAR:
            xSemaphoreTake(xMutexPI, portMAX_DELAY);
            resetarPI();
            piAtivo = false;
            xSemaphoreGive(xMutexPI);

            // Desliga relé imediatamente
            digitalWrite(relePin, LOW);
            desligarMotor();

            alertaInicialFeito = false;

            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            tempTemp  = setTemperatura;
            tempoTemp = setTempo;
            xSemaphoreGive(xMutexConfig);

            Serial.println("Cancelado — voltando a Selecao");
            break;

        // ── Finalizar: CRONOMETRO → PRONTO ──────────────

        case A_FINALIZAR:
            xSemaphoreTake(xMutexPI, portMAX_DELAY);
            resetarPI();
            piAtivo = false;
            xSemaphoreGive(xMutexPI);

            digitalWrite(relePin, LOW);
            desligarMotor();

            avisoSonoro();
            Serial.println("Cozimento concluido!");
            break;

        default:
            break;
    }
}

// =====================================================
// TRANSIÇÃO DE ESTADO
// =====================================================

void processarEvento(int evento)
{
    xSemaphoreTake(xMutexEstado, portMAX_DELAY);

    int acao          = acaoTabela         [estadoAtual][evento];
    int proximoEstado = proximoEstadoTabela[estadoAtual][evento];

    executarAcao(acao);
    estadoAtual = proximoEstado;

    xSemaphoreGive(xMutexEstado);
}

// =====================================================
// TASK: SENSOR (Core 1)
// Lê o MAX6675 a cada PERIODO_SENSOR_MS e envia para
// a fila xQueueTemperatura, consumida pela vTaskPI.
// =====================================================

void vTaskSensor(void* pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(PERIODO_SENSOR_MS));

        float temperatura = termopar.readCelsius();

        if (isnan(temperatura)) {
            Serial.println("[Sensor] Erro no termopar");
            // Envia valor sentinela para o PI não travar
            temperatura = -1.0f;
        }

        // Sobrescreve valor anterior na fila (overwrite)
        xQueueOverwrite(xQueueTemperatura, &temperatura);
    }
}

// =====================================================
// TASK: CONTROLADOR PI (Core 1)
// Roda a cada PERIODO_PI_MS.
// Lê a temperatura da fila, calcula PI, atualiza dutyPI.
// Também detecta EVT_TEMP_ATINGIDA e EVT_TEMPO_ESGOTADO.
// =====================================================

void vTaskPI(void* pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const float Ts = PERIODO_PI_MS / 1000.0f; // Ts em segundos

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(PERIODO_PI_MS));

        float temperatura = -1.0f;
        xQueuePeek(xQueueTemperatura, &temperatura, 0);

        if (temperatura < 0.0f) continue; // Leitura inválida, pula ciclo

        // Lê estado atual com proteção
        xSemaphoreTake(xMutexEstado, portMAX_DELAY);
        int estado = estadoAtual;
        xSemaphoreGive(xMutexEstado);

        // ── PRE_AQUECIMENTO: detecta T° atingida ────────
        if (estado == PRE_AQUECIMENTO)
{
    float setT;

    xSemaphoreTake(xMutexConfig, portMAX_DELAY);
    setT = setTemperatura;
    xSemaphoreGive(xMutexConfig);

    float erro = setT - temperatura;
float novoDuty = calcularPI(erro, Ts);

// Zona de aproximação
if (temperatura > setT - 10)
{
    novoDuty *= 0.3f;
}

if (temperatura > setT - 5)
{
    novoDuty *= 0.15f;
}

xSemaphoreTake(xMutexPI, portMAX_DELAY);
if (piAtivo)
    dutyPI = novoDuty;
xSemaphoreGive(xMutexPI);

    Serial.printf(
        "[PRE] T=%.1f | Alvo=%.0f | e=%.1f | duty=%.3f\n",
        temperatura,
        setT,
        erro,
        novoDuty
    );

    if (temperatura >= setT && !alertaInicialFeito)
    {
        alertaInicialFeito = true;
        processarEvento(EVT_TEMP_ATINGIDA);
    }
}

        // ── CRONOMETRO: PI em controle + verifica fim ────
        else if (estado == CRONOMETRO)
        {
            float setT;
            int   setT_s;
            xSemaphoreTake(xMutexConfig, portMAX_DELAY);
            setT   = setTemperatura;
            setT_s = setTempo;
            xSemaphoreGive(xMutexConfig);

            // Calcula PI
            float erro = setT - temperatura;
float novoDuty = calcularPI(erro, Ts);

if (temperatura > setT - 10)
{
    novoDuty *= 0.3f;
}

if (temperatura > setT - 5)
{
    novoDuty *= 0.15f;
}

novoDuty = constrain(novoDuty, 0.0f, 1.0f);

xSemaphoreTake(xMutexPI, portMAX_DELAY);
dutyPI = novoDuty;
xSemaphoreGive(xMutexPI);

            Serial.printf("[PI] T=%.1f | Alvo=%.0f | e=%.1f | duty=%.3f | I=%.4f\n",
                          temperatura, setT, erro, novoDuty, integrador);

            // Verifica fim do cronômetro
            unsigned long passado = (millis() - tempoInicial) / 1000;
            if ((int)passado >= setT_s) {
                processarEvento(EVT_CANCELAR); // reutiliza A_CANCELAR interno
                // Transição manual para PRONTO com A_FINALIZAR
                xSemaphoreTake(xMutexEstado, portMAX_DELAY);
                executarAcao(A_FINALIZAR);
                estadoAtual = PRONTO;
                xSemaphoreGive(xMutexEstado);
            }
        }
    }
}

// =====================================================
// TASK: RELÉ TPC (Core 1)
// Implementa Time Proportional Control para o SSR.
//
// A cada janela de JANELA_TPC_MS:
//   tempo_ligado  = dutyPI * JANELA_TPC_MS
//   tempo_deslig. = (1 - dutyPI) * JANELA_TPC_MS
//
// A task acorda a cada PERIODO_RELE_MS (100ms) e decide
// se o relé deve estar ligado ou desligado com base em
// onde estamos dentro da janela atual.
// =====================================================

void vTaskRele(void* pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();

    unsigned long inicioJanela = millis();

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(PERIODO_RELE_MS));

        xSemaphoreTake(xMutexPI, portMAX_DELAY);
        bool   ativo = piAtivo;
        float  duty  = dutyPI;
        xSemaphoreGive(xMutexPI);

        if (!ativo) {
            digitalWrite(relePin, LOW);
            inicioJanela = millis(); // reseta janela para quando voltar
            continue;
        }

        unsigned long agora        = millis();
        unsigned long posNaJanela  = (agora - inicioJanela) % JANELA_TPC_MS;
        unsigned long tempoLigado  = (unsigned long)(duty * JANELA_TPC_MS);

        if (posNaJanela < tempoLigado)
            digitalWrite(relePin, HIGH);
        else
            digitalWrite(relePin, LOW);
    }
}

// =====================================================
// TASK: DISPLAY (Core 0)
// Atualiza o OLED a cada PERIODO_DISPLAY_MS.
// Usa xMutexDisplay para proteger o barramento I2C.
// =====================================================

void vTaskDisplay(void* pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(PERIODO_DISPLAY_MS));

        xSemaphoreTake(xMutexEstado, portMAX_DELAY);
        int estado = estadoAtual;
        xSemaphoreGive(xMutexEstado);

        float temperatura = -1.0f;
        xQueuePeek(xQueueTemperatura, &temperatura, 0);

        xSemaphoreTake(xMutexConfig, portMAX_DELAY);
        float setT   = setTemperatura;
        int   setT_s = setTempo;
        float tTemp  = tempTemp;
        int   tTempo = tempoTemp;
        xSemaphoreGive(xMutexConfig);

        xSemaphoreTake(xMutexDisplay, portMAX_DELAY);

        switch (estado)
        {
            case SELECAO:
                telaSelecao_d(tTemp, tTempo);
                break;

            case PRE_AQUECIMENTO:
                if (temperatura >= 0.0f)
                    telaPreAquecimento_d(temperatura, setT);
                break;

            case CRONOMETRO: {
                int passado  = (int)((millis() - tempoInicial) / 1000);
                int restante = setT_s - passado;
                if (restante < 0) restante = 0;

                xSemaphoreTake(xMutexPI, portMAX_DELAY);
                float duty = dutyPI;
                xSemaphoreGive(xMutexPI);

                if (temperatura >= 0.0f)
                    telaCronometro_d(temperatura, setT, restante, duty);
                break;
            }

            case PRONTO:
                telaFinalizado_d();
                break;
        }

        xSemaphoreGive(xMutexDisplay);
    }
}

// =====================================================
// TASK: TECLADO (Core 0)
// Polling a cada PERIODO_TECLADO_MS.
// Mapeia tecla → evento e envia para processarEvento.
// =====================================================

void vTaskTeclado(void* pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime,
                        pdMS_TO_TICKS(PERIODO_TECLADO_MS));

        char tecla = teclado.getKey();

        if (tecla)
        {
            Serial.print("Tecla pressionada: ");
            Serial.println(tecla);
        }

        if (!tecla) continue;

        int evento = mapearTeclaParaEvento(tecla);

        Serial.print("Evento: ");
        Serial.println(evento);

        if (evento < 0) continue;

        processarEvento(evento);

        Serial.println("Processado");
    }
}

// =====================================================
// MAPEAMENTO TECLA → EVENTO
// =====================================================

int mapearTeclaParaEvento(char tecla)
{
    switch (tecla) {
        case '3': return EVT_INCREMENTA_TEMPO;
        case '9': return EVT_DECREMENTA_TEMPO;
        case '1': return EVT_INCREMENTA_TEMP;
        case '7': return EVT_DECREMENTA_TEMP;
        case '#': return EVT_CONFIRMAR;
        case '*': return EVT_CANCELAR;
        default:  return -1;
    }
}

// =====================================================
// BLUETOOTH LE — CONTROLE REMOTO (substitui o teclado)
// =====================================================
//
// Implementa o perfil "Nordic UART Service" (NUS), que é
// o padrão usado por praticamente todos os apps de
// "BLE Serial Terminal" com botões/macros configuráveis
// (ex.: "Serial Bluetooth Terminal" - Kai Morich).
//
// Cada botão do app deve enviar (sem '\n'/'\r') o MESMO
// caractere da tecla física que ele substitui:
//
//   '1' -> +5°C        '7' -> -5°C
//   '3' -> +1 min      '9' -> -1 min
//   '#' -> Confirmar   '*' -> Cancelar
//
// O ESP32 anuncia-se como "Airfryer-BLE". Ao conectar,
// crie macros no app com esses caracteres e pronto: cada
// toque equivale a pressionar a tecla correspondente.
// =====================================================

#define BLE_SERVICE_UUID      "6E400001-B5A3-F393-E0A9-E50E24DCCA9E" // Serviço NUS
#define BLE_CHAR_UUID_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E" // App -> ESP32 (comandos)
#define BLE_CHAR_UUID_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" // ESP32 -> App (feedback)

BLECharacteristic* pBleTx        = nullptr;
volatile bool      bleConectado  = false;

// ── Callbacks de conexão/desconexão ──────────────────
class BleServerCallbacks : public BLEServerCallbacks
{
    void onConnect(BLEServer* pServer)
    {
        bleConectado = true;
        Serial.println("BLE: app conectado");
    }

    void onDisconnect(BLEServer* pServer)
    {
        bleConectado = false;
        Serial.println("BLE: app desconectado - reiniciando anuncio");
        delay(200);
        pServer->getAdvertising()->start();
    }
};

// ── Callback de recebimento de comandos ──────────────
// Cada byte recebido é tratado exatamente como uma tecla
// do teclado matricial: vira um evento e é processado
// pela mesma máquina de estados (processarEvento).
class BleComandoCallbacks : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic* pCaracteristica)
    {
        String valor = pCaracteristica->getValue();

        for (size_t i = 0; i < valor.length(); i++)
        {
            char tecla = valor[i];

            // Ignora terminadores de linha que alguns apps enviam
            if (tecla == '\n' || tecla == '\r') continue;

            Serial.print("BLE recebeu: ");
            Serial.println(tecla);

            int evento = mapearTeclaParaEvento(tecla);

            if (evento < 0)
            {
                if (pBleTx && bleConectado)
                {
                    pBleTx->setValue("ERR: tecla invalida\n");
                    pBleTx->notify();
                }
                continue;
            }

            processarEvento(evento);

            if (pBleTx && bleConectado)
            {
                String resposta = "OK: '" + String(tecla) + "'\n";
                pBleTx->setValue(resposta.c_str());
                pBleTx->notify();
            }
        }
    }
};

// ── Inicialização do servidor BLE ────────────────────
void iniciaBLE()
{
    BLEDevice::init("Airfryer-BLE");

    BLEServer* pServer = BLEDevice::createServer();
    pServer->setCallbacks(new BleServerCallbacks());

    BLEService* pService = pServer->createService(BLE_SERVICE_UUID);

    // Característica de saída (ESP32 -> App), com notificação
    pBleTx = pService->createCharacteristic(
                 BLE_CHAR_UUID_TX,
                 BLECharacteristic::PROPERTY_NOTIFY);
    pBleTx->addDescriptor(new BLE2902());

    // Característica de entrada (App -> ESP32)
    BLECharacteristic* pBleRx = pService->createCharacteristic(
                 BLE_CHAR_UUID_RX,
                 BLECharacteristic::PROPERTY_WRITE |
                 BLECharacteristic::PROPERTY_WRITE_NR);
    pBleRx->setCallbacks(new BleComandoCallbacks());

    pService->start();

    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->start();

    Serial.println("BLE iniciado: anunciando como 'Airfryer-BLE'");
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
    Serial.begin(115200);

    pinMode(buzzerPin, OUTPUT);
    digitalWrite(buzzerPin, LOW);

    pinMode(relePin, OUTPUT);
    digitalWrite(relePin, LOW);

    // Inicializa ESC
    escMotor.setPeriodHertz(50);
    escMotor.attach(escPin, 1000, 2000);
    escMotor.writeMicroseconds(1000);
    delay(5000); // armamento do ESC

    desligarMotor();
    digitalWrite(relePin, LOW);

    // OLED
    Wire.begin(21, 22);
    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println("OLED nao encontrado");
        while (1);
    }

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 20);
    display.print("Airfryer");
    display.display();
    delay(2000);

    // Máquina de estados
    iniciaMaquinaEstados();
    estadoAtual = SELECAO;

    // Mutexes e filas
    xMutexEstado  = xSemaphoreCreateMutex();
    xMutexPI      = xSemaphoreCreateMutex();
    xMutexDisplay = xSemaphoreCreateMutex();
    xMutexConfig  = xSemaphoreCreateMutex();

    // Fila de temperatura: 1 posição, overwrite (sempre tem o valor mais recente)
    xQueueTemperatura = xQueueCreate(1, sizeof(float));

    // Tela inicial
    xSemaphoreTake(xMutexDisplay, portMAX_DELAY);
    telaSelecao_d(tempTemp, tempoTemp);
    xSemaphoreGive(xMutexDisplay);

    // ── Criação das tasks ────────────────────────────
    // Core 1: tasks de controle (tempo-crítico)
    xTaskCreatePinnedToCore(vTaskSensor,  "Sensor",  2048, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(vTaskPI,      "PI",      4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(vTaskRele,    "Rele",    2048, NULL, 4, NULL, 1); // maior prioridade

    // Core 0: tasks de interface (menos crítico)
    xTaskCreatePinnedToCore(vTaskDisplay, "Display", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(vTaskTeclado,
                        "Teclado",
                        4096,
                        NULL,
                        2,
                        NULL,
                        0);

    // ── Bluetooth LE (controle remoto, substitui o teclado) ──
    iniciaBLE();

    Serial.println("FreeRTOS tasks iniciadas");
}

// loop() fica vazio — FreeRTOS assume o controle
void loop() { vTaskDelete(NULL); }

// =====================================================
// FUNÇÕES DE HARDWARE
// =====================================================

void avisoSonoro()
{
    tone(buzzerPin, 500); delay(1000); noTone(buzzerPin);
    delay(200);
    tone(buzzerPin, 500); delay(1000); noTone(buzzerPin);
}

void ligarMotor()
{
    Serial.printf("LIGANDO MOTOR | PWM = %d\n", PWM_MOTOR);
    escMotor.writeMicroseconds(PWM_MOTOR);
}

void desligarMotor()
{
    escMotor.writeMicroseconds(1000);
}

// =====================================================
// FUNÇÕES DE TELA
// (sufixo _d = chamadas já dentro do mutex de display)
// =====================================================

void telaSelecao_d(float tTemp, int tTempo)
{
    display.clearDisplay();
    display.setTextSize(1);

    display.setCursor(0, 0);
    display.print("1/7 Temp  3/9 Tempo");

    display.setCursor(0, 18);
    display.print("T: ");
    display.print(tTemp, 0);
    display.print(" C");

    display.setCursor(0, 36);
    display.print("t: ");
    display.print(tTempo / 60);
    display.print(" min");

    display.setCursor(0, 54);
    display.print("* Canc    # OK");

    display.display();
}

void telaPreAquecimento_d(float temperatura, float setT)
{
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("Pre-aquecendo...");

    display.setTextSize(2);
    display.setCursor(0, 14);
    display.print(temperatura, 1);
    display.print("C");

    display.setTextSize(1);
    display.setCursor(0, 40);
    display.print("Alvo: ");
    display.print(setT, 0);
    display.print("C");

    display.setCursor(0, 54);
    display.print("* Cancelar");

    display.display();
}

void telaCronometro_d(float temperatura, float setT, int restante, float duty)
{
    int minutos  = restante / 60;
    int segundos = restante % 60;

    char bufTempo[6];
    snprintf(bufTempo, sizeof(bufTempo), "%02d:%02d", minutos, segundos);

    display.clearDisplay();

    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print(temperatura, 1);
    display.print("C / ");
    display.print(setT, 0);
    display.print("C");

    display.setTextSize(3);
    display.setCursor(10, 18);
    display.print(bufTempo);

    display.setTextSize(1);
    display.setCursor(0, 50);
    display.print("PI:");
    display.print((int)(duty * 100));
    display.print("%  * Canc");

    display.display();
}

void telaFinalizado_d()
{
    display.clearDisplay();
    display.setTextSize(2);
    display.setCursor(10, 10);
    display.print("Pronto!");

    display.setTextSize(1);
    display.setCursor(10, 38);
    display.print("Retire o alimento");

    display.setCursor(10, 52);
    display.print("# para novo ciclo");

    display.display();
}
