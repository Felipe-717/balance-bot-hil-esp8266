#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_common.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/portable.h"
#include "uart.h"
#include "espressif/esp8266/uart_register.h"
#include "../../tinyml.c"
#include "model_selection.h"

#ifndef ENABLE_TINYML_3D
#define ENABLE_TINYML_3D 0
#endif

#if ENABLE_TINYML_3D
float tinyml_predict_3d(const float state[4]);
#endif

namespace {
constexpr size_t kLineCapacity = 128;
constexpr portTickType millisecondsToTicks(unsigned milliseconds) {
    return (milliseconds + portTICK_RATE_MS - 1) / portTICK_RATE_MS;
}
constexpr portTickType kControlTimeout = millisecondsToTicks(100);
constexpr float kForceLimit = 10.0f;

struct Frame { uint32_t seq; float state[4]; };
struct TraceEvent { uint8_t task; uint32_t start; uint32_t duration; };
xQueueHandle rxQueue = nullptr;
xQueueHandle frameQueue = nullptr;
xSemaphoreHandle txMutex = nullptr;
volatile bool rxOverflow = false;
volatile portTickType lastValidFrame = 0;
volatile bool safetyEnabled = false;
xTaskHandle taskHandles[3] = {};
volatile char taskStates[3] = {'B', 'B', 'B'};
volatile uint32_t taskCounts[3] = {};
volatile uint32_t inferLastUs = 0, inferMaxUs = 0, droppedFrames = 0;
// Temporizacion (comando L): ISR->uart_rx y periodo entre tramas visto por tinyml_infer, en us.
volatile uint32_t isrNewlineUs = 0, isrLatLastUs = 0, isrLatMaxUs = 0, isrLatCount = 0;
volatile uint32_t isrLatSumUs = 0, periodMinUs = UINT32_MAX, periodMaxUs = 0, periodCount = 0;
volatile uint32_t periodSumUs = 0, lastInferStartUs = 0;
TraceEvent traceEvents[64];
unsigned traceNext = 0, traceCount = 0;
const signed char kRxName[] = "uart_rx";
const signed char kInferName[] = "tinyml_infer";
const signed char kSafetyName[] = "safety_watch";

enum Status : int { kOk = 0, kBadFrame = 1, kNonFinite = 2, kQueueFull = 3 };
volatile TinyModel activeModel = TinyModel::twoD;

void sendByte(char byte);
void recordTrace(uint8_t task, uint32_t start) {
    const uint32_t duration = system_get_time() - start;
    taskENTER_CRITICAL();
    traceEvents[traceNext] = {task, start, duration};
    traceNext = (traceNext + 1) % 64;
    if (traceCount < 64) ++traceCount;
    taskEXIT_CRITICAL();
}

bool parseDiagnostic(char *line, uint32_t *sequence) {
    if ((line[0] != 'D' && line[0] != 'G' && line[0] != 'L') || line[1] != ',') return false;
    char *cursor = line + 2;
    if (*cursor < '0' || *cursor > '9') return false;
    char *end = nullptr;
    const unsigned long parsed = strtoul(cursor, &end, 10);
    if (end == cursor || *end != '\0' || parsed > UINT32_MAX) return false;
    *sequence = static_cast<uint32_t>(parsed);
    return true;
}

void sendDiagnostic(uint32_t sequence) {
    char response[256];
    const int length = snprintf(response, sizeof(response),
        "T,%lu,%lu,%lu,%u,uart_rx:%c:%u:%lu:4,tinyml_infer:%c:%u:%lu:3,safety_watch:%c:%u:%lu:5,%lu,%lu,%lu\n",
        static_cast<unsigned long>(sequence), static_cast<unsigned long>(xTaskGetTickCount() * portTICK_RATE_MS),
        static_cast<unsigned long>(xPortGetFreeHeapSize()), uxTaskGetNumberOfTasks(),
        taskStates[0], uxTaskGetStackHighWaterMark(taskHandles[0]), static_cast<unsigned long>(taskCounts[0]),
        taskStates[1], uxTaskGetStackHighWaterMark(taskHandles[1]), static_cast<unsigned long>(taskCounts[1]),
        taskStates[2], uxTaskGetStackHighWaterMark(taskHandles[2]), static_cast<unsigned long>(taskCounts[2]),
        static_cast<unsigned long>(inferLastUs), static_cast<unsigned long>(inferMaxUs), static_cast<unsigned long>(droppedFrames));
    if (length > 0 && static_cast<size_t>(length) < sizeof(response)) {
        xSemaphoreTake(txMutex, portMAX_DELAY);
        for (int i = 0; i < length; ++i) sendByte(response[i]);
        xSemaphoreGive(txMutex);
    }
}

void sendTrace(uint32_t sequence) {
    static TraceEvent copy[48];
    taskENTER_CRITICAL();
    const unsigned count = traceCount < 48 ? traceCount : 48;
    const unsigned first = (traceNext + 64 - count) % 64;
    for (unsigned i = 0; i < count; ++i) copy[i] = traceEvents[(first + i) % 64];
    const uint32_t now = system_get_time();
    taskEXIT_CRITICAL();
    char part[64];
    xSemaphoreTake(txMutex, portMAX_DELAY);
    int length = snprintf(part, sizeof(part), "G,%lu,%lu,%u,", static_cast<unsigned long>(sequence), static_cast<unsigned long>(now), count);
    for (int i = 0; i < length; ++i) sendByte(part[i]);
    for (unsigned j = 0; j < count; ++j) {
        length = snprintf(part, sizeof(part), "%s%u:%lu:%lu", j ? ";" : "", copy[j].task,
                          static_cast<unsigned long>(copy[j].start), static_cast<unsigned long>(copy[j].duration));
        for (int i = 0; i < length; ++i) sendByte(part[i]);
    }
    sendByte('\n');
    xSemaphoreGive(txMutex);
}

void sendTiming(uint32_t sequence) {
    char response[128];
    taskENTER_CRITICAL();
    const unsigned long v[8] = {isrLatCount, isrLatLastUs, isrLatMaxUs, isrLatSumUs,
                                periodCount, periodCount ? periodMinUs : 0, periodMaxUs, periodSumUs};
    isrLatCount = isrLatMaxUs = isrLatSumUs = 0;  // cada L devuelve la ventana desde el L anterior
    periodCount = periodMaxUs = periodSumUs = 0;
    periodMinUs = UINT32_MAX;
    taskEXIT_CRITICAL();
    const int length = snprintf(response, sizeof(response), "L,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                                static_cast<unsigned long>(sequence), v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
    if (length > 0 && static_cast<size_t>(length) < sizeof(response)) {
        xSemaphoreTake(txMutex, portMAX_DELAY);
        for (int i = 0; i < length; ++i) sendByte(response[i]);
        xSemaphoreGive(txMutex);
    }
}

void IRAM_ATTR uartRxIsr(void *) {
    portBASE_TYPE woken = pdFALSE;
    while ((READ_PERI_REG(UART_STATUS(UART0)) & (UART_RXFIFO_CNT << UART_RXFIFO_CNT_S)) != 0) {
        const uint8_t byte = READ_PERI_REG(UART_FIFO(UART0)) & UART_RXFIFO_RD_BYTE;
        if (byte == '\n') isrNewlineUs = system_get_time();
        if (xQueueSendFromISR(rxQueue, &byte, &woken) != pdTRUE) rxOverflow = true;
    }
    WRITE_PERI_REG(UART_INT_CLR(UART0), UART_RXFIFO_FULL_INT_CLR | UART_RXFIFO_TOUT_INT_CLR);
    if (woken) portYIELD();
}

void sendByte(char byte) {
    while (((READ_PERI_REG(UART_STATUS(UART0)) >> UART_TXFIFO_CNT_S) & UART_TXFIFO_CNT) >= 126) {
        taskYIELD();
    }
    WRITE_PERI_REG(UART_FIFO(UART0), static_cast<uint8_t>(byte));
}

void sendResponse(uint32_t sequence, float force, Status status) {
    char response[64];
    const int length = snprintf(response, sizeof(response), "A,%lu,%.6f,%d\n",
                                static_cast<unsigned long>(sequence), force,
                                static_cast<int>(status));
    if (length > 0 && static_cast<size_t>(length) < sizeof(response)) {
        xSemaphoreTake(txMutex, portMAX_DELAY);
        for (int i = 0; i < length; ++i) sendByte(response[i]);
        xSemaphoreGive(txMutex);
    }
}

void sendModelResponse(uint32_t sequence, ModelSelectionStatus status) {
    const char *stage = status == ModelSelectionStatus::unavailable ? "unavailable" :
                        activeModel == TinyModel::threeD ? "experimental" : "baseline";
    char response[80];
    const int length = snprintf(response, sizeof(response), "R,%lu,%s,%d,%s\n",
                                static_cast<unsigned long>(sequence), modelName(activeModel),
                                static_cast<int>(status), stage);
    if (length > 0 && static_cast<size_t>(length) < sizeof(response)) {
        xSemaphoreTake(txMutex, portMAX_DELAY);
        for (int i = 0; i < length; ++i) sendByte(response[i]);
        xSemaphoreGive(txMutex);
    }
}

bool parseFloat(char **cursor, float *value, bool hasComma) {
    char *end = nullptr;
    const float parsed = strtof(*cursor, &end);
    if (end == *cursor || !std::isfinite(parsed)) return false;
    if (hasComma) {
        if (*end != ',') return false;
        *cursor = end + 1;
    } else {
        if (*end != '\0') return false;
        *cursor = end;
    }
    *value = parsed;
    return true;
}

bool parseFrame(char *line, uint32_t *sequence, float state[4], Status *status) {
    const size_t length = strlen(line);
    if (length && line[length - 1] == '\r') line[length - 1] = '\0';
    if (line[0] != 'S' || line[1] != ',') return false;

    char *cursor = line + 2;
    if (*cursor < '0' || *cursor > '9') return false;
    char *end = nullptr;
    const unsigned long parsedSequence = strtoul(cursor, &end, 10);
    if (end == cursor || *end != ',' || parsedSequence > UINT32_MAX) return false;
    *sequence = static_cast<uint32_t>(parsedSequence);
    cursor = end + 1;

    for (int i = 0; i < 4; ++i) {
        if (!parseFloat(&cursor, &state[i], i != 3)) {
            *status = kNonFinite;
            return false;
        }
    }
    *status = kOk;
    return true;
}

void processLine(char *line) {
    if (line[0] == 'M') {
        ModelCommand command = {};
        if (!parseModelCommand(line, &command)) {
            sendModelResponse(0, ModelSelectionStatus::invalid);
            return;
        }
        TinyModel model = activeModel;
        const ModelSelectionStatus status = selectModel(
            command.requested, ENABLE_TINYML_3D != 0, &model);
        activeModel = model;
        sendModelResponse(command.sequence, status);
        return;
    }

    uint32_t diagnosticSequence = 0;
    if (parseDiagnostic(line, &diagnosticSequence)) {
        if (line[0] == 'D') sendDiagnostic(diagnosticSequence);
        else if (line[0] == 'G') sendTrace(diagnosticSequence);
        else sendTiming(diagnosticSequence);
        return;
    }
    if (line[0] == 'D' || line[0] == 'G' || line[0] == 'L') return;

    uint32_t sequence = 0;
    float state[4] = {};
    Status status = kBadFrame;
    if (!parseFrame(line, &sequence, state, &status)) {
        sendResponse(sequence, 0.0f, status);
        return;
    }

    Frame frame = {};
    frame.seq = sequence;
    memcpy(frame.state, state, sizeof(state));
    if (xQueueSend(frameQueue, &frame, 0) != pdTRUE) {
        ++droppedFrames;
        sendResponse(sequence, 0.0f, kQueueFull);
    }
}

void rxTask(void *) {
    char line[kLineCapacity];
    size_t used = 0;
    bool discardUntilNewline = false;
    uint8_t byte = 0;
    for (;;) {
        taskStates[0] = 'R';
        if (rxOverflow) {
            rxOverflow = false;
            used = 0;
            discardUntilNewline = true;
            sendResponse(0, 0.0f, kBadFrame);
        }
        taskStates[0] = 'B';
        if (xQueueReceive(rxQueue, &byte, millisecondsToTicks(10)) != pdTRUE) continue;
        taskStates[0] = 'R';
        if (byte == '\n') {
            if (!discardUntilNewline && used > 0) {
                line[used] = '\0';
                const uint32_t start = system_get_time();
                const uint32_t latency = start - isrNewlineUs;
                isrLatLastUs = latency;
                if (latency > isrLatMaxUs) isrLatMaxUs = latency;
                isrLatSumUs += latency;
                ++isrLatCount;
                ++taskCounts[0];
                processLine(line);
                recordTrace(0, start);
            }
            used = 0;
            discardUntilNewline = false;
        } else if (!discardUntilNewline && used + 1 < sizeof(line)) {
            line[used++] = static_cast<char>(byte);
        } else {
            used = 0;
            discardUntilNewline = true;
        }
    }
}

void inferTask(void *) {
    Frame frame;
    for (;;) {
        taskStates[1] = 'B';
        if (xQueueReceive(frameQueue, &frame, portMAX_DELAY) != pdTRUE) continue;
        taskStates[1] = 'R';
        const uint32_t start = system_get_time();
        if (lastInferStartUs != 0) {
            const uint32_t period = start - lastInferStartUs;
            if (period < periodMinUs) periodMinUs = period;
            if (period > periodMaxUs) periodMaxUs = period;
            periodSumUs += period;
            ++periodCount;
        }
        lastInferStartUs = start;
        lastValidFrame = xTaskGetTickCount();
        safetyEnabled = true;
        ++taskCounts[1];
        const uint32_t inferStart = system_get_time();
#if ENABLE_TINYML_3D
        float force = activeModel == TinyModel::threeD ? tinyml_predict_3d(frame.state) : tinyml_predict(frame.state);
#else
        float force = tinyml_predict(frame.state);
#endif
        const uint32_t elapsed = system_get_time() - inferStart;
        inferLastUs = elapsed;
        if (elapsed > inferMaxUs) inferMaxUs = elapsed;
        if (!std::isfinite(force)) {
            safetyEnabled = false;
            sendResponse(frame.seq, 0.0f, kNonFinite);
        } else {
            sendResponse(frame.seq, force, kOk);
        }
        recordTrace(1, start);
    }
}

void safetyTask(void *) {
    for (;;) {
        taskStates[2] = 'R';
        const uint32_t start = system_get_time();
        ++taskCounts[2];
        const portTickType now = xTaskGetTickCount();
        if (safetyEnabled && (now - lastValidFrame) > kControlTimeout) safetyEnabled = false;
        recordTrace(2, start);
        taskStates[2] = 'B';
        vTaskDelay(millisecondsToTicks(10));
    }
}

void configureUart() {
    UART_ConfigTypeDef config = {};
    config.baud_rate = BIT_RATE_115200;
    config.data_bits = UART_WordLength_8b;
    config.parity = USART_Parity_None;
    config.stop_bits = USART_StopBits_1;
    config.flow_ctrl = USART_HardwareFlowControl_None;
    config.UART_RxFlowThresh = 0;
    config.UART_InverseMask = UART_None_Inverse;
    UART_ParamConfig(UART0, &config);

    UART_ResetFifo(UART0);
    WRITE_PERI_REG(UART_INT_CLR(UART0), UART_INTR_MASK);
    CLEAR_PERI_REG_MASK(UART_INT_ENA(UART0), UART_INTR_MASK);

    UART_IntrConfTypeDef intr = {};
    intr.UART_IntrEnMask = UART_RXFIFO_FULL_INT_ENA | UART_RXFIFO_TOUT_INT_ENA;
    intr.UART_RX_FifoFullIntrThresh = 1;
    intr.UART_RX_TimeOutIntrThresh = 2;
    UART_IntrConfig(UART0, &intr);
    UART_intr_handler_register(reinterpret_cast<void *>(uartRxIsr), nullptr);
    ETS_UART_INTR_ENABLE();
}
}  // namespace

extern "C" uint32 user_rf_cal_sector_set(void) {
    const flash_size_map flashMap = system_get_flash_size_map();
    switch (flashMap) {
        case FLASH_SIZE_4M_MAP_256_256: return 128 - 5;
        case FLASH_SIZE_8M_MAP_512_512: return 256 - 5;
        case FLASH_SIZE_16M_MAP_512_512:
        case FLASH_SIZE_16M_MAP_1024_1024: return 512 - 5;
        case FLASH_SIZE_32M_MAP_512_512:
        case FLASH_SIZE_32M_MAP_1024_1024: return 1024 - 5;
        default: return 0;
    }
}

extern "C" void user_init(void) {
    rxQueue = xQueueCreate(256, sizeof(uint8_t));
    frameQueue = xQueueCreate(4, sizeof(Frame));
    txMutex = xSemaphoreCreateMutex();
    if (!rxQueue || !frameQueue || !txMutex) return;
    xTaskCreate(rxTask, kRxName, 2048, nullptr, 4, &taskHandles[0]);
    xTaskCreate(inferTask, kInferName, 1024, nullptr, 3, &taskHandles[1]);
    xTaskCreate(safetyTask, kSafetyName, 512, nullptr, 5, &taskHandles[2]);
    configureUart();
}
