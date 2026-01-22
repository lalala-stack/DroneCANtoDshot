#include "app_logic.h"
#include "main.h"
#include "canard_dynamic_node_id_client.h"
#include "dma.h"
#include <string.h>
#include <stdio.h>

extern CanardInstance canard_ins;
extern CanardDynIDClient dynid_client;
extern uint8_t node_unique_id[16];
extern float tim2_ticks_per_us;
extern TIM_HandleTypeDef htim2;
extern CAN_HandleTypeDef hcan;
extern DMA_HandleTypeDef hdma_tim2_up;

#define DSHOT_FRAME_BITS 16
#define DSHOT_IDLE_VALUE 0u
#define DSHOT_MIN_THROTTLE 48u
#define DSHOT_MAX_THROTTLE 2047u
#define DSHOT_DEFAULT_RATE 600u

// DShot timing derived from current TIM2 clock (72MHz when APB1 prescale=2)
static uint16_t dshot_arr = 119u;         // ARR for DShot600: (72MHz/600k) - 1
static uint16_t dshot_high_ticks = 90u;   // ~75% duty
static uint16_t dshot_low_ticks  = 45u;   // ~37.5% duty
static uint16_t dshot_buf[DSHOT_FRAME_BITS + 1]; // trailing 0 keeps line low between frames

ParamEntry params[PARAM_COUNT] = {
    {"can_node_id", 50.0f, 0.0f, 127.0f, 50.0f, true},
    {"ch0_map", 0.0f, -1.0f, 3.0f, 0.0f, true},
    {"ch1_map", 1.0f, -1.0f, 3.0f, 1.0f, true},
    {"ch2_map", 2.0f, -1.0f, 3.0f, 2.0f, true},
    {"ch3_map", 3.0f, -1.0f, 3.0f, 3.0f, true},
    {"dshot_rate", 600.0f, 150.0f, 1200.0f, 600.0f, true}
};

int8_t pending_node_id = -1;
bool restart_pending = false;
uint32_t restart_request_time_ms = 0;

// transport stats
static uint64_t stats_transfers_tx = 0;
static uint64_t stats_transfers_rx = 0;
static uint64_t stats_transfer_errors = 0;
static uint64_t stats_frames_tx = 0;
static uint64_t stats_frames_rx = 0;
static uint64_t stats_can_errors = 0;

static uint16_t dshot_calc_arr(uint16_t rate)
{
    switch (rate) {
        case 1200: return 59u;   // (72MHz / 1.2MHz) - 1
        case 600:  return 119u;  // (72MHz / 600kHz) - 1
        case 300:  return 239u;  // (72MHz / 300kHz) - 1
        case 150:  return 479u;  // (72MHz / 150kHz) - 1
        default:   return 119u;  // fallback to DShot600
    }
}

static void dshot_update_timing(uint16_t rate)
{
    dshot_arr = dshot_calc_arr(rate);
    const uint32_t period_counts = (uint32_t)dshot_arr + 1u;
    dshot_high_ticks = (uint16_t)((period_counts * 3u) / 4u);      // ~75%
    dshot_low_ticks  = (uint16_t)((period_counts * 3u) / 8u);      // ~37.5%
}

static uint16_t dshot_select_rate(float value)
{
    const uint16_t opts[] = {150u, 300u, 600u, 1200u};
    uint16_t target = (value > 0.0f) ? (uint16_t)(value + 0.5f) : 0u;
    uint16_t best = opts[0];
    uint16_t best_diff = (opts[0] > target) ? (opts[0] - target) : (target - opts[0]);
    for (size_t i = 1; i < sizeof(opts) / sizeof(opts[0]); i++) {
        uint16_t diff = (opts[i] > target) ? (opts[i] - target) : (target - opts[i]);
        if (diff < best_diff) {
            best = opts[i];
            best_diff = diff;
        }
    }
    return best;
}

static void dshot_apply_timer_regs(void)
{
    __HAL_TIM_DISABLE(&htim2);
    __HAL_TIM_SET_AUTORELOAD(&htim2, dshot_arr);
    __HAL_TIM_SET_COUNTER(&htim2, 0u);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0u);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0u);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0u);
}

static void dshot_set_rate(uint16_t rate)
{
    dshot_update_timing(rate);
    dshot_apply_timer_regs();
}

static uint16_t dshot_pack(uint16_t value, bool telemetry)
{
    value &= 0x07FFu;
    uint16_t packet = (uint16_t)((value << 5) | ((telemetry ? 1u : 0u) << 4));
    uint16_t csum = 0;
    uint16_t csum_data = packet;
    for (uint8_t i = 0; i < 3; i++) {
        csum ^= csum_data;
        csum_data >>= 4;
    }
    csum &= 0x0Fu;
    packet |= csum;
    return packet;
}

static void dshot_build_buffer(uint16_t packet)
{
    for (int8_t i = DSHOT_FRAME_BITS - 1; i >= 0; i--) {
        const bool bit = (packet >> i) & 0x1u;
        const uint16_t duty = bit ? dshot_high_ticks : dshot_low_ticks;
        const uint8_t idx = (uint8_t)(DSHOT_FRAME_BITS - 1 - i);
        dshot_buf[idx] = duty;
    }
    dshot_buf[DSHOT_FRAME_BITS] = 0u; // ensure low between frames
}

static inline uint32_t dshot_ccr_address(uint8_t ch)
{
    volatile uint32_t *base = &htim2.Instance->CCR1;
    return (uint32_t)(base + ch);
}

static HAL_StatusTypeDef dshot_send_raw(uint8_t ch, uint16_t packet)
{
    if (ch >= 4) {
        return HAL_ERROR;
    }

    dshot_build_buffer(packet);

    __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_UPDATE);
    HAL_DMA_Abort(&hdma_tim2_up);

    HAL_StatusTypeDef st = HAL_DMA_Start(&hdma_tim2_up,
                                         (uint32_t)dshot_buf,
                                         dshot_ccr_address(ch),
                                         DSHOT_FRAME_BITS + 1u);
    if (st != HAL_OK) {
        return st;
    }

    __HAL_TIM_SET_COUNTER(&htim2, 0u);
    __HAL_TIM_ENABLE_DMA(&htim2, TIM_DMA_UPDATE);
    __HAL_TIM_ENABLE(&htim2);

    // 一个帧最长 ~16*6.67us(DShot150) < 200us；轮询等待即可
    st = HAL_DMA_PollForTransfer(&hdma_tim2_up, HAL_DMA_FULL_TRANSFER, 10u);

    __HAL_TIM_DISABLE_DMA(&htim2, TIM_DMA_UPDATE);
    return st;
}

static uint16_t dshot_from_norm(float norm)
{
    if (norm <= 0.0f) {
        return DSHOT_IDLE_VALUE;
    }
    if (norm > 1.0f) {
        norm = 1.0f;
    }
    const float span = (float)(DSHOT_MAX_THROTTLE - DSHOT_MIN_THROTTLE);
    const uint16_t val = (uint16_t)(norm * span) + DSHOT_MIN_THROTTLE;
    return (val > DSHOT_MAX_THROTTLE) ? DSHOT_MAX_THROTTLE : val;
}

void stats_inc_frame_tx(void) { stats_frames_tx++; }
void stats_inc_frame_rx(void) { stats_frames_rx++; }
void stats_inc_transfer_tx(void) { stats_transfers_tx++; }
void stats_inc_transfer_rx(void) { stats_transfers_rx++; }
void stats_inc_transfer_error(void) { stats_transfer_errors++; }
void stats_inc_can_error(void) { stats_can_errors++; }

#define PARAM_STORE_MAGIC   0x50415241u // 'PARA'
#define PARAM_STORE_VERSION 2u
#define PARAM_STORE_ADDR    0x0800FC00u // adjust for >64K parts

typedef struct {
    uint32_t magic;
    uint32_t version;
    float values[PARAM_COUNT];
    uint32_t crc;
} ParamStoreImage;

static uint32_t param_crc32(const void* data, size_t len)
{
    const uint8_t* p = (const uint8_t*)data;
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1u)));
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

bool save_params_to_flash(void)
{
    ParamStoreImage img;
    img.magic = PARAM_STORE_MAGIC;
    img.version = PARAM_STORE_VERSION;
    for (int i = 0; i < PARAM_COUNT; i++) {
        img.values[i] = params[i].value;
    }
    img.crc = param_crc32(&img, sizeof(img) - sizeof(img.crc));

    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = PARAM_STORE_ADDR;
    erase.NbPages = 1;
    uint32_t page_error = 0;
    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        printf("[Param] Flash erase failed err=0x%lX\r\n", (unsigned long)page_error);
        return false;
    }

    uint32_t* src = (uint32_t*)&img;
    size_t words = sizeof(img) / sizeof(uint32_t);
    for (size_t i = 0; i < words; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, PARAM_STORE_ADDR + i * 4u, src[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            printf("[Param] Flash program failed idx=%lu\r\n", (unsigned long)i);
            return false;
        }
    }

    HAL_FLASH_Lock();
    return true;
}

void load_params_from_flash(void)
{
    const ParamStoreImage* img = (const ParamStoreImage*)PARAM_STORE_ADDR;
    if (img->magic != PARAM_STORE_MAGIC || img->version != PARAM_STORE_VERSION) {
        return;
    }
    uint32_t crc = param_crc32(img, sizeof(*img) - sizeof(img->crc));
    if (crc != img->crc) {
        printf("[Param] CRC mismatch, ignore stored values\r\n");
        return;
    }
    for (int i = 0; i < PARAM_COUNT; i++) {
        params[i].value = img->values[i];
    }
}

static int32_t get_mapped_channel(uint8_t logical_index) {
    if (logical_index >= 4) {
        return -1;
    }
    float v = params[1 + logical_index].value;
    return (int32_t)(v + (v >= 0 ? 0.5f : -0.5f));
}

void processActuatorCommands(uavcan_equipment_actuator_ArrayCommand* cmd) {
    for (uint8_t i = 0; i < cmd->commands.len; i++) {
        uavcan_equipment_actuator_Command* single_cmd = &cmd->commands.data[i];
        int32_t ch = get_mapped_channel(single_cmd->actuator_id);
        if (ch < 0 || ch > 3) {
            continue;
        }
        const uint16_t throttle = dshot_from_norm(single_cmd->command_value);
        (void)dshot_send_raw((uint8_t)ch, dshot_pack(throttle, false));
    }
}

void processEscRawCommand(uavcan_equipment_esc_RawCommand* raw, uint8_t source_node_id) {
    printf("[ESC] src=%u len=%d\r\n", (unsigned)source_node_id, raw->cmd.len);
    for (uint8_t i = 0; i < raw->cmd.len && i < 4; i++) {
        const int16_t rc = raw->cmd.data[i];
        float norm = (float)rc / 8192.0f;
        if (norm < -1.0f) norm = -1.0f;
        if (norm > 1.0f) norm = 1.0f;
        int32_t ch = get_mapped_channel(i);
        const uint16_t throttle = dshot_from_norm(norm);
        printf("  ESC[%d] rc=%d norm=%.3f throttle=%u ch=%ld\r\n", i, rc, norm, throttle, (long)ch);
        if (ch < 0 || ch > 3) {
            continue;
        }
        (void)dshot_send_raw((uint8_t)ch, dshot_pack(throttle, false));
    }
}

void handleGetNodeInfo(CanardInstance* ins, CanardRxTransfer* transfer) {
    printf("[GetNodeInfo] Request Received from Node %d\r\n", transfer->source_node_id);
    uavcan_protocol_GetNodeInfoResponse resp;
    memset(&resp, 0, sizeof(resp));
    read_unique_id(resp.hardware_version.unique_id);
    resp.hardware_version.major = 1;
    resp.hardware_version.minor = 0;
    resp.software_version.major = 1;
    resp.software_version.minor = 0;
    resp.software_version.optional_field_flags = 0;
    resp.software_version.vcs_commit = 0;
    resp.status.uptime_sec = HAL_GetTick() / 1000;
    resp.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    resp.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    const char* name = "org.ardupilot.cantodshot";
    resp.name.len = strlen(name);
    resp.name.data = (uint8_t*)name;
    static uint8_t buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    uint32_t len = uavcan_protocol_GetNodeInfoResponse_encode(&resp, buffer);
    int16_t res = canardRequestOrRespond(ins, transfer->source_node_id,
                           UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE,
                           UAVCAN_PROTOCOL_GETNODEINFO_ID,
                           &transfer->transfer_id,
                           transfer->priority,
                           CanardResponse,
                           buffer,
                           len);
    if(res <= 0) {
        printf("[GetNodeInfo] Reply Failed: %d\r\n", res);
    } else {
        printf("[GetNodeInfo] Reply Enqueued, len=%lu\r\n", (unsigned long)len);
    }
}

void handleParamGetSet(CanardInstance* ins, CanardRxTransfer* transfer) {
    static uavcan_protocol_param_GetSetRequest req;
    static uint8_t name_buf[92];
    uint8_t* p_name_buf = name_buf;
    memset(&req, 0, sizeof(req));
    memset(name_buf, 0, sizeof(name_buf));
    if (uavcan_protocol_param_GetSetRequest_decode(transfer, transfer->payload_len, &req, &p_name_buf) < 0) {
        printf("[Param] Decode Failed\r\n");
        return;
    }
    if(req.name.len > 0) {
        printf("[Param] Request Name(len=%d): %.*s\r\n", req.name.len, req.name.len, req.name.data);
    } else {
        printf("[Param] Request Index: %d\r\n", req.index);
    }
    printf("[Param] union_tag=%d int=%lld real=%.3f bool=%d payload_len=%lu\r\n",
           req.value.union_tag,
           (long long)req.value.integer_value,
           req.value.real_value,
           req.value.boolean_value,
           (unsigned long)transfer->payload_len);
    ParamEntry* found = NULL;
    if (req.name.len == 0) {
        if (req.index < PARAM_COUNT) {
            found = &params[req.index];
        }
    } else {
        for (int i=0; i<PARAM_COUNT; i++) {
            if (strncmp((const char*)req.name.data, params[i].name, req.name.len) == 0 &&
                strlen(params[i].name) == (size_t)req.name.len) {
                found = &params[i];
                break;
            }
        }
    }
    if (found && req.value.union_tag != UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY) {
        if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE) {
            found->value = (float)req.value.integer_value;
        } else if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE) {
            found->value = req.value.real_value;
        } else if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE) {
            found->value = req.value.boolean_value ? 1.0f : 0.0f;
        }
        if (found->value < found->min) found->value = found->min;
        if (found->value > found->max) found->value = found->max;
        if (found->is_integer) {
            found->value = (float)((int32_t)(found->value + (found->value >= 0 ? 0.5f : -0.5f)));
        }
        printf("[Param] Set %s = %f\r\n", found->name, found->value);
        if (strcmp(found->name, "can_node_id") == 0) {
            uint8_t new_id = (uint8_t)found->value;
            if (new_id == 0 || (new_id >= CANARD_MIN_NODE_ID && new_id <= CANARD_MAX_NODE_ID)) {
                pending_node_id = (int8_t)new_id;
                printf("[Param] Pending Node ID = %d (will apply after handler)\r\n", new_id);
            } else {
                printf("[Param] Node ID out of range: %d\r\n", new_id);
            }
        }
        if (strcmp(found->name, "dshot_rate") == 0) {
            uint16_t rate = dshot_select_rate(found->value);
            found->value = (float)rate;
            dshot_set_rate(rate);
            printf("[DShot] Rate set to %u kHz\r\n", rate);
        }
    }
    static uavcan_protocol_param_GetSetResponse resp;
    memset(&resp, 0, sizeof(resp));
    if (found) {
        resp.name.len = strlen(found->name);
        resp.name.data = (uint8_t*)found->name;
        if (found->is_integer) {
            resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
            resp.value.integer_value = (int64_t)found->value;
            resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
            resp.default_value.integer_value = (int64_t)found->def;
            resp.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
            resp.min_value.integer_value = (int64_t)found->min;
            resp.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
            resp.max_value.integer_value = (int64_t)found->max;
        } else {
            resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
            resp.value.real_value = found->value;
            resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
            resp.default_value.real_value = found->def;
            resp.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
            resp.min_value.real_value = found->min;
            resp.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
            resp.max_value.real_value = found->max;
        }
    } else {
        resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
        printf("[Param] Not found, reply empty\r\n");
    }
    static uint8_t buffer[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];
    uint32_t len = uavcan_protocol_param_GetSetResponse_encode(&resp, buffer);
    int16_t res = canardRequestOrRespond(ins, transfer->source_node_id,
                           UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE,
                           UAVCAN_PROTOCOL_PARAM_GETSET_ID,
                           &transfer->transfer_id,
                           transfer->priority,
                           CanardResponse,
                           buffer,
                           len);
    if(res <= 0) {
        printf("[Param] Reply Failed: %d\r\n", res);
    } else {
        printf("[Param] Reply len=%lu queued\r\n", (unsigned long)len);
    }
}

void handleParamExecuteOpcode(CanardInstance* ins, CanardRxTransfer* transfer) {
    static uavcan_protocol_param_ExecuteOpcodeRequest req;
    uint8_t* dyn_buf = NULL;
    memset(&req, 0, sizeof(req));
    bool ok = false;
    if (uavcan_protocol_param_ExecuteOpcodeRequest_decode(transfer, transfer->payload_len, &req, &dyn_buf) >= 0) {
        if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE) {
            ok = save_params_to_flash();
            printf("[Param] SAVE opcode result=%d\r\n", ok);
        } else if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE) {
            for (int i = 0; i < PARAM_COUNT; i++) {
                params[i].value = params[i].def;
            }
            pending_node_id = (int8_t)params[0].value;
            dshot_set_rate(dshot_select_rate(params[PARAM_IDX_DSHOT_RATE].value));
            ok = save_params_to_flash();
            printf("[Param] ERASE opcode result=%d\r\n", ok);
        }
    }
    uavcan_protocol_param_ExecuteOpcodeResponse resp;
    resp.ok = ok;
    static uint8_t buffer[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
    uint32_t len = uavcan_protocol_param_ExecuteOpcodeResponse_encode(&resp, buffer);
    int16_t res = canardRequestOrRespond(ins, transfer->source_node_id,
                           UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE,
                           UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID,
                           &transfer->transfer_id,
                           transfer->priority,
                           CanardResponse,
                           buffer,
                           len);
    if (res <= 0) {
        printf("[Param] ExecuteOpcode reply failed: %d\r\n", res);
    }
}

void handleRestartNode(CanardInstance* ins, CanardRxTransfer* transfer) {
    static uavcan_protocol_RestartNodeRequest req;
    uint8_t* dyn_buf = NULL;
    memset(&req, 0, sizeof(req));
    int32_t dec = uavcan_protocol_RestartNodeRequest_decode(transfer, transfer->payload_len, &req, &dyn_buf);
    bool ok = (dec >= 0) && (req.magic_number == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);
    uavcan_protocol_RestartNodeResponse resp;
    resp.ok = ok;
    static uint8_t buffer[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];
    uint32_t len = uavcan_protocol_RestartNodeResponse_encode(&resp, buffer);
    int16_t res = canardRequestOrRespond(ins, transfer->source_node_id,
                           UAVCAN_PROTOCOL_RESTARTNODE_SIGNATURE,
                           UAVCAN_PROTOCOL_RESTARTNODE_ID,
                           &transfer->transfer_id,
                           transfer->priority,
                           CanardResponse,
                           buffer,
                           len);
    if (res <= 0) {
        printf("[RestartNode] Reply Failed: %d\r\n", res);
        return;
    }
    if (ok) {
        restart_pending = true;
        restart_request_time_ms = HAL_GetTick();
        printf("[RestartNode] Accepted, scheduling reset\r\n");
    } else {
        printf("[RestartNode] Reject magic=0x%llX\r\n", (unsigned long long)req.magic_number);
    }
}

void handleGetTransportStats(CanardInstance* ins, CanardRxTransfer* transfer) {
    (void)transfer;
    uavcan_protocol_GetTransportStatsResponse resp;
    memset(&resp, 0, sizeof(resp));
    resp.transfers_tx = stats_transfers_tx;
    resp.transfers_rx = stats_transfers_rx;
    resp.transfer_errors = stats_transfer_errors;
    static uavcan_protocol_CANIfaceStats iface_stats[UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_CAN_IFACE_STATS_MAX_LENGTH];
    resp.can_iface_stats.len = 1;
    resp.can_iface_stats.data = iface_stats;
    iface_stats[0].frames_tx = stats_frames_tx;
    iface_stats[0].frames_rx = stats_frames_rx;
    iface_stats[0].errors   = stats_can_errors;
    static uint8_t buffer[UAVCAN_PROTOCOL_GETTRANSPORTSTATS_RESPONSE_MAX_SIZE];
    uint32_t len = uavcan_protocol_GetTransportStatsResponse_encode(&resp, buffer);
    int16_t res = canardRequestOrRespond(ins, transfer->source_node_id,
                           UAVCAN_PROTOCOL_GETTRANSPORTSTATS_SIGNATURE,
                           UAVCAN_PROTOCOL_GETTRANSPORTSTATS_ID,
                           &transfer->transfer_id,
                           transfer->priority,
                           CanardResponse,
                           buffer,
                           len);
    if (res <= 0) {
        printf("[GetTransportStats] Reply Failed: %d\r\n", res);
    }
}

void dshot_init_timer(void)
{
    uint16_t rate = dshot_select_rate(params[PARAM_IDX_DSHOT_RATE].value);
    params[PARAM_IDX_DSHOT_RATE].value = (float)rate;
    dshot_set_rate(rate);
}

// Stats increment helpers for TX/RX; called from ISR/main contexts
void app_logic_on_tx_ok(void) {
    stats_frames_tx++;
    stats_transfers_tx++;
}

void app_logic_on_tx_fail(void) {
    stats_transfer_errors++;
    stats_can_errors++;
}

void app_logic_on_rx_handled(int16_t cr) {
    if (cr >= 0) {
        stats_transfers_rx++;
    } else {
        stats_transfer_errors++;
    }
}

void app_logic_on_frame_rx(void) {
    stats_frames_rx++;
}
