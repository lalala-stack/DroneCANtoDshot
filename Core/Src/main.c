/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
#pragma anon_unions
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "canard.h"
#include "canard_internals.h"
#include "uavcan/equipment/actuator/ArrayCommand.h"
#include "uavcan/equipment/esc/RawCommand.h"
#include "uavcan/protocol/NodeStatus.h"
#include "uavcan/protocol/GetNodeInfo.h"
#include "uavcan/protocol/param/GetSet.h"
#include "uavcan/protocol/param/ExecuteOpcode.h"
#include "uavcan/protocol/RestartNode.h"
#include "uavcan/protocol/GetTransportStats.h"
#include <stdio.h>
#include "canard_dynamic_node_id_client.h"
#include "app_logic.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// 函数声明
bool shouldAcceptTransfer(const CanardInstance* ins,
                         uint64_t* out_data_type_signature,
                         uint16_t data_type_id,
                         CanardTransferType transfer_type,
                         uint8_t source_node_id);
void onTransferReception(CanardInstance* ins, CanardRxTransfer* transfer);
void processCanRxFrames(void);
void processCanTxQueue(void);
int16_t sendActuatorCommand(CanardInstance* ins, uint8_t actuator_id, float value);
int16_t sendNodeStatusRequest(CanardInstance* ins, uint8_t target_node_id);
void publishNodeStatus(void);
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// CANARD
CanardInstance canard_ins;
uint8_t canard_memory_pool[4096]; //内存池

// Dynamic Node ID client
CanardDynIDClient dynid_client;
uint8_t node_unique_id[16];

static uint8_t node_status_transfer_id = 0;

//接受到的数据储存
static uavcan_equipment_actuator_ArrayCommand rx_actuator_cmd;

// 参数存储 (演示用)
float tim2_ticks_per_us = 1.0f; // updated at init to scale 1-2ms to CCR
static bool dyn_allocation_active = false;
static uint32_t dyn_last_req_ms = 0;
static bool dyn_followup_pending = false; // schedule immediate follow-up chunk after allocator echo
static uint32_t dyn_followup_deadline_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void read_unique_id(uint8_t* out_uid);
static void start_dynamic_allocation(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void early_gpio_pulse(void)
{
  // Minimal RCC/GPIO setup before HAL_Init to check if code runs at all
  // Enable GPIOC clock
  RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
  // Configure PC13 as push-pull output, max 2 MHz
  GPIOC->CRH &= ~(GPIO_CRH_MODE13 | GPIO_CRH_CNF13);
  GPIOC->CRH |= (0x2u << GPIO_CRH_MODE13_Pos); // 2 MHz output, push-pull
  // Pulse twice quickly
  GPIOC->BSRR = GPIO_BSRR_BR13;
  for (volatile uint32_t i = 0; i < 100000; i++);
  GPIOC->BSRR = GPIO_BSRR_BS13;
  for (volatile uint32_t i = 0; i < 100000; i++);
  GPIOC->BSRR = GPIO_BSRR_BR13;
  for (volatile uint32_t i = 0; i < 100000; i++);
  GPIOC->BSRR = GPIO_BSRR_BS13;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  early_gpio_pulse();
  uint16_t led_cnt = 0;

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  // Boot checkpoint 1: GPIO OK
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
  HAL_Delay(10);
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
  MX_DMA_Init();
  MX_CAN_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  printf("[BOOT] Inits done (GPIO/DMA/CAN/TIM2/UART)\r\n");
  printf("[BOOT] DroneCAN->DShot starting...\r\n");
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // quick blink to confirm boot reached user code
  // 加载已保存的参数（若校验通过），否则保持默认值
  load_params_from_flash();

  dshot_init_timer();
  // 读取MCU唯一ID
  read_unique_id(node_unique_id);
  printf("UID: ");
  for(int i=0; i<16; i++) printf("%02X ", node_unique_id[i]);
  printf("\r\n");

  // 如果存储的节点ID为0且现场没有分配器，先用默认固定ID，避免不发送心跳
  if ((uint8_t)(params[0].value + 0.5f) == 0) {
    params[0].value = 50.0f;
    printf("[Param] Node ID stored as 0, fallback to 50 (fixed)\r\n");
  }

  // 启动TIM2的4个PWM通道
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

  // 初始化libcanard
  canardInit(&canard_ins,
             canard_memory_pool,
             sizeof(canard_memory_pool),
             onTransferReception,
             shouldAcceptTransfer,
             NULL);

  canardDynIDClientInit(&dynid_client, node_unique_id);
    uint8_t initial_node_id = (uint8_t)(params[0].value + 0.5f);
  if (initial_node_id == 0) {
      start_dynamic_allocation();
  } else {
      canardSetLocalNodeID(&canard_ins, initial_node_id);
      printf("[CAN] Local Node ID = %u (fixed)\r\n", initial_node_id);
  }

  // 初始化CAN过滤器（放宽，接收所有包）
  CAN_FilterTypeDef filter;
  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000;
  filter.FilterIdLow = 0x0000;
  filter.FilterMaskIdHigh = 0x0000;
  filter.FilterMaskIdLow = 0x0000;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.SlaveStartFilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan, &filter);

  // 启动CAN
  if (HAL_CAN_Start(&hcan) != HAL_OK) {
    printf("[CAN] HAL_CAN_Start failed err=0x%lX\r\n", (unsigned long)HAL_CAN_GetError(&hcan));
  }
  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
    printf("[CAN] ActivateNotification failed err=0x%lX\r\n", (unsigned long)HAL_CAN_GetError(&hcan));
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 固定ID模式：直接处理发送队列
    processCanTxQueue();

    // 如果有待应用的节点ID，移到主循环中执行，避免在服务传输过程中切换导致分片被拒绝
    if (pending_node_id >= 0 && pending_node_id <= CANARD_MAX_NODE_ID) {
        uint8_t new_id = (uint8_t)pending_node_id;
        if (new_id == 0) {
            start_dynamic_allocation();
        } else {
            dyn_allocation_active = false;
            canardSetLocalNodeID(&canard_ins, new_id);
        }
        params[0].value = (float)new_id;
        pending_node_id = -1;
        printf("[Param] Applied Node ID = %d\r\n", new_id);
    }

    if (dyn_allocation_active) {
        uint8_t allocated = canardDynIDClientGetNodeID(&dynid_client);
        if (allocated != 0 && allocated <= CANARD_MAX_NODE_ID) {
            canardSetLocalNodeID(&canard_ins, allocated);
            dyn_allocation_active = false;
            params[0].value = (float)allocated;
            printf("[DynID] Allocated Node ID = %d\r\n", allocated);
            dyn_followup_pending = false;
        } else if (dyn_followup_pending && HAL_GetTick() >= dyn_followup_deadline_ms && dynid_client.uid_prefix_len < sizeof(node_unique_id)) {
            (void)canardDynIDClientStart(&dynid_client, &canard_ins, 0);
            dyn_last_req_ms = HAL_GetTick();
            dyn_followup_pending = false;
        } else if (HAL_GetTick() - dyn_last_req_ms >= 1000 && dynid_client.uid_prefix_len < sizeof(node_unique_id)) {
            (void)canardDynIDClientStart(&dynid_client, &canard_ins, 0);
            dyn_last_req_ms = HAL_GetTick();
        }
      } else {
        // Fixed ID: ensure we don't accidentally stay at 0
        if (canardGetLocalNodeID(&canard_ins) == 0) {
          uint8_t nid = (uint8_t)(params[0].value + 0.5f);
          if (nid == 0) {
            nid = 50;
            params[0].value = 50.0f;
          }
          canardSetLocalNodeID(&canard_ins, nid);
          printf("[CAN] Reapply Local Node ID = %u\r\n", nid);
        }
    }
    
    // 发送心跳包 (1Hz)
    static uint32_t last_node_status_time = 0;
    if (HAL_GetTick() - last_node_status_time >= 1000)
    {
        publishNodeStatus();
        last_node_status_time = HAL_GetTick();
      printf("[CAN] HB tick nid=%u txq=%s err=0x%lX\r\n",
           canardGetLocalNodeID(&canard_ins),
           (canardPeekTxQueue(&canard_ins) ? "pending" : "empty"),
           (unsigned long)HAL_CAN_GetError(&hcan));
    }

    // 清理过期的传输
    uint64_t timestamp = HAL_GetTick() * 1000; // 转换为微秒
    canardCleanupStaleTransfers(&canard_ins, timestamp);

    // 如收到 RestartNode 请求，等回复排队后再复位，避免截断响应
    if (restart_pending) {
        bool tx_empty = (canardPeekTxQueue(&canard_ins) == NULL);
        bool waited = (HAL_GetTick() - restart_request_time_ms) > 200;
        if (tx_empty || waited) {
            NVIC_SystemReset();
        }
    }
    
    HAL_Delay(1); // 短暂延迟

    // 简单心跳 LED 闪烁
    if (led_cnt >= 1000) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        led_cnt = 0;
    } else {
        led_cnt++;
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static void start_dynamic_allocation(void)
{
  dyn_allocation_active = true;
  dyn_followup_pending = false;
  dyn_last_req_ms = HAL_GetTick();
  (void)canardDynIDClientStart(&dynid_client, &canard_ins, 0);
}

void read_unique_id(uint8_t* out_uid)
{
  const uint32_t* uid = (uint32_t*)UID_BASE;
  memcpy(out_uid, uid, 12);
  memset(out_uid + 12, 0, 4);
}

bool shouldAcceptTransfer(const CanardInstance* ins,
             uint64_t* out_data_type_signature,
             uint16_t data_type_id,
             CanardTransferType transfer_type,
             uint8_t source_node_id)
{
  (void)ins;
  (void)source_node_id;
  switch (data_type_id) {
    case UAVCAN_EQUIPMENT_ACTUATOR_ARRAYCOMMAND_ID:
      *out_data_type_signature = UAVCAN_EQUIPMENT_ACTUATOR_ARRAYCOMMAND_SIGNATURE;
      return transfer_type == CanardTransferTypeBroadcast;
    case UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID:
      *out_data_type_signature = UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_SIGNATURE;
      return transfer_type == CanardTransferTypeBroadcast;
    case UAVCAN_PROTOCOL_GETNODEINFO_ID:
      *out_data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE;
      return transfer_type == CanardTransferTypeRequest;
    case UAVCAN_PROTOCOL_PARAM_GETSET_ID:
      *out_data_type_signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE;
      return transfer_type == CanardTransferTypeRequest;
    case UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID:
      *out_data_type_signature = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE;
      return transfer_type == CanardTransferTypeRequest;
    case UAVCAN_PROTOCOL_RESTARTNODE_ID:
      *out_data_type_signature = UAVCAN_PROTOCOL_RESTARTNODE_SIGNATURE;
      return transfer_type == CanardTransferTypeRequest;
    case UAVCAN_PROTOCOL_GETTRANSPORTSTATS_ID:
      *out_data_type_signature = UAVCAN_PROTOCOL_GETTRANSPORTSTATS_SIGNATURE;
      return transfer_type == CanardTransferTypeRequest;
    default:
      return false;
  }
}

void onTransferReception(CanardInstance* ins, CanardRxTransfer* transfer)
{
  switch (transfer->data_type_id) {
    case UAVCAN_EQUIPMENT_ACTUATOR_ARRAYCOMMAND_ID: {
      uint8_t* dyn = NULL;
      memset(&rx_actuator_cmd, 0, sizeof(rx_actuator_cmd));
      if (uavcan_equipment_actuator_ArrayCommand_decode(transfer, transfer->payload_len, &rx_actuator_cmd, &dyn) >= 0) {
        processActuatorCommands(&rx_actuator_cmd);
      }
      break;
    }
    case UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID: {
      static uavcan_equipment_esc_RawCommand raw;
      uint8_t* dyn = NULL;
      memset(&raw, 0, sizeof(raw));
      if (uavcan_equipment_esc_RawCommand_decode(transfer, transfer->payload_len, &raw, &dyn) >= 0) {
        processEscRawCommand(&raw, transfer->source_node_id);
      }
      break;
    }
    case UAVCAN_PROTOCOL_GETNODEINFO_ID:
      handleGetNodeInfo(ins, transfer);
      break;
    case UAVCAN_PROTOCOL_PARAM_GETSET_ID:
      handleParamGetSet(ins, transfer);
      break;
    case UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID:
      handleParamExecuteOpcode(ins, transfer);
      break;
    case UAVCAN_PROTOCOL_RESTARTNODE_ID:
      handleRestartNode(ins, transfer);
      break;
    case UAVCAN_PROTOCOL_GETTRANSPORTSTATS_ID:
      handleGetTransportStats(ins, transfer);
      break;
    default:
      break;
  }
}

void processCanRxFrames(void)
{
  // RX 在中断回调中处理，这里占位保持接口
}

void processCanTxQueue(void)
{
  const CanardCANFrame* txf = canardPeekTxQueue(&canard_ins);
  while (txf != NULL) {
    CAN_TxHeaderTypeDef hdr = {0};
    hdr.IDE = CAN_ID_EXT;
    hdr.RTR = (txf->id & CANARD_CAN_FRAME_RTR) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    hdr.ExtId = txf->id & CANARD_CAN_EXT_ID_MASK;
    hdr.DLC = txf->data_len;
    uint32_t mailbox = 0;
    if (HAL_CAN_AddTxMessage(&hcan, &hdr, (uint8_t*)txf->data, &mailbox) == HAL_OK) {
      canardPopTxQueue(&canard_ins);
      stats_inc_frame_tx();
      stats_inc_transfer_tx();
      txf = canardPeekTxQueue(&canard_ins);
    } else {
      // 邮箱忙，稍后重试
      printf("[CAN] AddTx busy/err=0x%lX\r\n", (unsigned long)HAL_CAN_GetError(&hcan));
      break;
    }
  }
}

int16_t sendActuatorCommand(CanardInstance* ins, uint8_t actuator_id, float value)
{
  (void)ins; (void)actuator_id; (void)value;
  return 0;
}

int16_t sendNodeStatusRequest(CanardInstance* ins, uint8_t target_node_id)
{
  (void)ins; (void)target_node_id;
  return 0;
}

void publishNodeStatus(void)
{
  uavcan_protocol_NodeStatus status;
  status.uptime_sec = HAL_GetTick() / 1000u;
  status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
  status.mode = dyn_allocation_active ? UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION
                    : UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
  status.sub_mode = 0;
  status.vendor_specific_status_code = 0;
  static uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
  const uint32_t len = uavcan_protocol_NodeStatus_encode(&status, buffer);
  int16_t res = canardBroadcast(&canard_ins,
                  UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
                  UAVCAN_PROTOCOL_NODESTATUS_ID,
                  &node_status_transfer_id,
                  CANARD_TRANSFER_PRIORITY_LOW,
                  buffer,
                  len);
  if (res <= 0) {
    stats_inc_transfer_error();
    printf("[CAN] NodeStatus enqueue fail res=%d nid=%u\r\n", res, canardGetLocalNodeID(&canard_ins));
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef rx_hdr;
  uint8_t rx_data[8];
  if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK) {
    return;
  }
  CanardCANFrame rx_frame;
  memset(&rx_frame, 0, sizeof(rx_frame));
  rx_frame.id = (rx_hdr.IDE == CAN_ID_EXT) ? rx_hdr.ExtId : rx_hdr.StdId;
  if (rx_hdr.IDE == CAN_ID_EXT) {
    rx_frame.id |= CANARD_CAN_FRAME_EFF; // only set EFF flag for extended frames
  }
  if (rx_hdr.RTR == CAN_RTR_REMOTE) {
    rx_frame.id |= CANARD_CAN_FRAME_RTR;
  }
  rx_frame.data_len = rx_hdr.DLC;
  memcpy(rx_frame.data, rx_data, rx_hdr.DLC);
  const uint64_t ts_usec = (uint64_t)HAL_GetTick() * 1000u;
  int16_t cr = canardHandleRxFrame(&canard_ins, &rx_frame, ts_usec);
  app_logic_on_frame_rx();
  app_logic_on_rx_handled(cr);
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan_ptr)
{
  (void)hcan_ptr;
  stats_inc_can_error();
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  // Blink fast on PC13 to signal fault
  while (1)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(100);
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
