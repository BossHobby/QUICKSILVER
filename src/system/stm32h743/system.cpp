#include "stm32h7xx.h"

#if !defined(HSE_VALUE)
#define HSE_VALUE ((uint32_t)8000000)
#endif

#if !defined(CSI_VALUE)
#define CSI_VALUE ((uint32_t)4000000)
#endif

#if !defined(HSI_VALUE)
#define HSI_VALUE ((uint32_t)64000000)
#endif

static_assert(HSE_VALUE == 8000000U, "PLL1 dividers assume an 8 MHz HSE crystal");

static constexpr uint32_t VECT_TAB_OFFSET = 0x00;

uint32_t SystemCoreClock = 64000000;
uint32_t SystemD2Clock = 64000000;
const uint8_t D1CorePrescTable[16] = {0, 0, 0, 0, 1, 2, 3, 4, 1, 2, 3, 4, 6, 7, 8, 9};

typedef struct {
  uint8_t m;
  uint16_t n;
  uint8_t p;
  uint8_t q;
  uint8_t r;
  uint32_t vos;
  uint32_t vci_range;
  uint32_t flash_latency;
} pll_config_t;

// 8 MHz HSE / 4 = 2 MHz VCI (RCC_PLL1VCIRANGE_1: 2-4 MHz)
// Rev.Y (and Rev.X): 400 MHz SYSCLK, 200 MHz AXI, VOS1, RM0433 Table 12: 2WS
static constexpr pll_config_t pll1_config_rev_y = {
    .m = 4,
    .n = 400,
    .p = 2,
    .q = 8,
    .r = 5,
    .vos = PWR_REGULATOR_VOLTAGE_SCALE1,
    .vci_range = RCC_PLL1VCIRANGE_1,
    .flash_latency = FLASH_LATENCY_2,
};

// Rev.V: 480 MHz SYSCLK, 240 MHz AXI, VOS0, AN5312 Table 1: 4WS
static constexpr pll_config_t pll1_config_rev_v = {
    .m = 4,
    .n = 480,
    .p = 2,
    .q = 8,
    .r = 5,
    .vos = PWR_REGULATOR_VOLTAGE_SCALE0,
    .vci_range = RCC_PLL1VCIRANGE_1,
    .flash_latency = FLASH_LATENCY_4,
};

static void error_handler() {
  while (1) {
  }
}

static void system_clock_hse_config() {
  const pll_config_t *pll = (HAL_GetREVID() == REV_ID_V) ? &pll1_config_rev_v : &pll1_config_rev_y;

  // SYSCFG clock is already enabled by system_clock_config(); VOS0 enables
  // overdrive via SYSCFG->PWRCR.ODEN after VOS1 is ready (RM0433 6.6.2).
  __HAL_PWR_VOLTAGESCALING_CONFIG(pll->vos);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
  }

  // Discharge PH0/PH1 before enabling HSE to avoid slow HSERDY startup
  // (observed on H743/H750 Rev.V, analogous to STM32L4 ES0250 2.3.22).
  __HAL_RCC_GPIOH_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOH, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);

  GPIO_InitTypeDef gpio_init = {};
  gpio_init.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
  gpio_init.Pull = GPIO_NOPULL;
  gpio_init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOH, &gpio_init);

  RCC_OscInitTypeDef osc_init = {};
  osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc_init.HSEState = RCC_HSE_ON;
  osc_init.PLL.PLLState = RCC_PLL_ON;
  osc_init.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc_init.PLL.PLLM = pll->m;
  osc_init.PLL.PLLN = pll->n;
  osc_init.PLL.PLLP = pll->p;
  osc_init.PLL.PLLQ = pll->q;
  osc_init.PLL.PLLR = pll->r;
  osc_init.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  osc_init.PLL.PLLRGE = pll->vci_range;

  const HAL_StatusTypeDef status = HAL_RCC_OscConfig(&osc_init);
  if (status == HAL_TIMEOUT) {
    // HSERDY can occasionally stall permanently on H7; a reset recovers it.
    NVIC_SystemReset();
  }
  if (status != HAL_OK) {
    error_handler();
  }

  RCC_ClkInitTypeDef clk_init = {};
  clk_init.ClockType = RCC_CLOCKTYPE_SYSCLK |
                       RCC_CLOCKTYPE_HCLK |
                       RCC_CLOCKTYPE_D1PCLK1 |
                       RCC_CLOCKTYPE_PCLK1 |
                       RCC_CLOCKTYPE_PCLK2 |
                       RCC_CLOCKTYPE_D3PCLK1;
  clk_init.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk_init.SYSCLKDivider = RCC_SYSCLK_DIV1;
  clk_init.AHBCLKDivider = RCC_HCLK_DIV2;
  clk_init.APB3CLKDivider = RCC_APB3_DIV2;
  clk_init.APB1CLKDivider = RCC_APB1_DIV2;
  clk_init.APB2CLKDivider = RCC_APB2_DIV2;
  clk_init.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&clk_init, pll->flash_latency) != HAL_OK) {
    error_handler();
  }
}

static void system_clock_config() {
  // Enable SYSCFG before voltage scaling so VOS0 writes to SYSCFG->PWRCR take effect.
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  if (HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY) != HAL_OK) {
    error_handler();
  }

  // Enter VOS1 first; Rev.V transitions from VOS1 to VOS0 in system_clock_hse_config().
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
  }

  system_clock_hse_config();

  // I/O compensation cell requires CSI ready and SYSCFG clocked (RM0433 12.2.1).
  while ((RCC->CR & RCC_CR_CSIRDY) == 0) {
  }
  HAL_EnableCompensationCell();
  while ((SYSCFG->CCCSR & SYSCFG_CCCSR_READY) == 0) {
  }

  // Wait for HSI48 before routing it to USB OTG.
  while ((RCC->CR & RCC_CR_HSI48RDY) == 0) {
  }

  // Peripheral clocks:
  //   USB         <- HSI48 (48 MHz, trimmed by CRS from USB2 SOF)
  //   USART16     <- D2PCLK2 (120 MHz Rev.V / 100 MHz Rev.Y)
  //   USART234578 <- D2PCLK1 (120 MHz / 100 MHz)
  //   SPI123      <- PLL1Q   (120 MHz / 100 MHz)
  //   SPI45       <- D2PCLK1 (120 MHz / 100 MHz)
  //   SPI6        <- D3PCLK1 (120 MHz / 100 MHz)
  //   I2C123/I2C4 <- D2PCLK1 / D3PCLK1
  RCC_PeriphCLKInitTypeDef periph_clk = {};
  periph_clk.PeriphClockSelection = RCC_PERIPHCLK_USB |
                                    RCC_PERIPHCLK_USART16 |
                                    RCC_PERIPHCLK_USART234578 |
                                    RCC_PERIPHCLK_SPI123 |
                                    RCC_PERIPHCLK_SPI45 |
                                    RCC_PERIPHCLK_SPI6 |
                                    RCC_PERIPHCLK_I2C123 |
                                    RCC_PERIPHCLK_I2C4;
  periph_clk.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
  periph_clk.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;
  periph_clk.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
  periph_clk.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL;
  periph_clk.Spi45ClockSelection = RCC_SPI45CLKSOURCE_D2PCLK1;
  periph_clk.Spi6ClockSelection = RCC_SPI6CLKSOURCE_D3PCLK1;
  periph_clk.I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1;
  periph_clk.I2c4ClockSelection = RCC_I2C4CLKSOURCE_D3PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&periph_clk) != HAL_OK) {
    error_handler();
  }

  RCC_CRSInitTypeDef crs_init = {
      .Prescaler = RCC_CRS_SYNC_DIV1,
      .Source = RCC_CRS_SYNC_SOURCE_USB2,
      .Polarity = RCC_CRS_SYNC_POLARITY_RISING,
      .ReloadValue = RCC_CRS_RELOADVALUE_DEFAULT,
      .ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT,
      .HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT,
  };
  __HAL_RCC_CRS_CLK_ENABLE();
  HAL_RCCEx_CRSConfig(&crs_init);
}

static void mpu_dma_ram_init() {
  // Region 0 maps D2 SRAM (DMA_RAM) non-cacheable and execute-never before
  // enabling D-cache so speculative reads cannot allocate stale lines there.
  // mpu_init() later adds stack guards in regions 1..N while keeping region 0.
  ARM_MPU_Disable();
  ARM_MPU_SetRegion(
      ARM_MPU_RBAR(0, D2_AHBSRAM_BASE),
      ARM_MPU_RASR(1, ARM_MPU_AP_FULL, 1, 1, 0, 0, 0, ARM_MPU_REGION_SIZE_256KB));
  ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk);
  __DSB();
  __ISB();
}

__attribute__((__used__)) void SystemInit() {
#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
  SCB->CPACR |= ((3UL << 10 * 2) | (3UL << 11 * 2));
#endif

  // Switch SYSCLK to HSI before clearing HSE/PLL bits, and start CSI
  // (compensation cell) and HSI48 (USB) early. HSE stays off until
  // system_clock_hse_config() discharges PH0/PH1.
  RCC->CR |= RCC_CR_HSION | RCC_CR_CSION | RCC_CR_HSI48ON;
  while ((RCC->CR & RCC_CR_HSIRDY) == 0) {
  }
  RCC->CFGR = 0x00000000;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
  }
  RCC->CR = RCC_CR_HSION | RCC_CR_CSION | RCC_CR_HSI48ON;
  RCC->D1CFGR = 0x00000000;
  RCC->D2CFGR = 0x00000000;
  RCC->D3CFGR = 0x00000000;
  RCC->PLLCKSELR = 0x00000000;
  RCC->PLLCFGR = 0x00000000;
  RCC->PLL1DIVR = 0x00000000;
  RCC->PLL1FRACR = 0x00000000;
  RCC->PLL2DIVR = 0x00000000;
  RCC->PLL2FRACR = 0x00000000;
  RCC->PLL3DIVR = 0x00000000;
  RCC->PLL3FRACR = 0x00000000;
  RCC->CIER = 0x00000000;

  // ES0392 2.2.9: cap AXI SRAM read-issuing capability to 1 on Rev.Y (fixed in Rev.V).
  if (HAL_GetREVID() < REV_ID_V) {
    *((__IO uint32_t *)0x51008108) = 0x00000001;
  }

  SCB->VTOR = FLASH_BANK1_BASE | VECT_TAB_OFFSET;

  HAL_Init();
  system_clock_config();

  // Configure DMA_RAM non-cacheable before enabling L1 caches.
  mpu_dma_ram_init();
  SCB_EnableICache();
  SCB_EnableDCache();
}
