#include "driver/motor_dshot.h"

#include <stdint.h>

#include "core/failloop.h"
#include "core/profile.h"
#include "core/project.h"
#include "driver/dma.h"
#include "driver/gpio.h"
#include "driver/interrupt.h"
#include "driver/rcc.h"

#ifdef USE_DSHOT_BITBANG

static uint32_t dshot_tim_dier_mask(timer_channel_t ch) {
  switch (ch) {
  case TIMER_CH1:
  case TIMER_CH1N:
    return TIM_DIER_CC1DE;
  case TIMER_CH2:
  case TIMER_CH2N:
    return TIM_DIER_CC2DE;
  case TIMER_CH3:
  case TIMER_CH3N:
    return TIM_DIER_CC3DE;
  case TIMER_CH4:
  case TIMER_CH4N:
    return TIM_DIER_CC4DE;
  default:
    return 0;
  }
}

void dshot_init_gpio_port(dshot_gpio_port_t *port) {
  const timer_def_t *tim = &timer_defs[TIMER_TAG_TIM(port->timer_tag)];

  rcc_enable(tim->rcc);

  // setup timer to 1/3 of the full bit time
  LL_TIM_InitTypeDef tim_init;
  LL_TIM_StructInit(&tim_init);
  tim_init.Autoreload = dshot_symbol_time;
  tim_init.Prescaler = 0;
  tim_init.ClockDivision = 0;
  tim_init.CounterMode = LL_TIM_COUNTERMODE_UP;
  LL_TIM_Init(tim->instance, &tim_init);
  LL_TIM_EnableARRPreload(tim->instance);
  LL_TIM_DisableMasterSlaveMode(tim->instance);

  LL_TIM_OC_InitTypeDef tim_oc_init;
  LL_TIM_OC_StructInit(&tim_oc_init);
  tim_oc_init.OCMode = LL_TIM_OCMODE_PWM1;
  tim_oc_init.OCIdleState = LL_TIM_OCIDLESTATE_HIGH;
  tim_oc_init.OCState = LL_TIM_OCSTATE_ENABLE;
  tim_oc_init.OCPolarity = LL_TIM_OCPOLARITY_LOW;
  tim_oc_init.CompareValue = 10;

  const uint32_t ch = timer_channel_val(TIMER_TAG_CH(port->timer_tag));
  LL_TIM_OC_Init(tim->instance, ch, &tim_oc_init);
  LL_TIM_OC_EnablePreload(tim->instance, ch);

  const dma_stream_def_t *dma = &dma_stream_defs[target.dma[port->dma_device].dma];
  dma_enable_rcc(dma);
  LL_DMA_DeInit(dma->port, dma->stream_index);

  LL_DMA_InitTypeDef dma_init;
  LL_DMA_StructInit(&dma_init);
#if defined(STM32H7) || defined(STM32G4)
  dma_init.PeriphRequest = target.dma[port->dma_device].request;
#else
  dma_init.Channel = dma_map_channel(target.dma[port->dma_device].channel);
#endif
  dma_init.PeriphOrM2MSrcAddress = 0x0; // overwritten later
  dma_init.MemoryOrM2MDstAddress = 0x0; // overwritten later
  dma_init.Direction = LL_DMA_DIRECTION_MEMORY_TO_PERIPH;
  dma_init.NbData = DSHOT_DMA_BUFFER_SIZE;
  dma_init.PeriphOrM2MSrcIncMode = LL_DMA_PERIPH_NOINCREMENT;
  dma_init.MemoryOrM2MDstIncMode = LL_DMA_MEMORY_INCREMENT;
  dma_init.PeriphOrM2MSrcDataSize = LL_DMA_PDATAALIGN_WORD;
  dma_init.MemoryOrM2MDstDataSize = LL_DMA_MDATAALIGN_WORD;
  dma_init.Mode = LL_DMA_MODE_NORMAL;
  dma_init.Priority = LL_DMA_PRIORITY_VERYHIGH;
#ifndef STM32G4
  dma_init.FIFOMode = LL_DMA_FIFOMODE_DISABLE;
  dma_init.MemBurst = LL_DMA_MBURST_SINGLE;
  dma_init.PeriphBurst = LL_DMA_PBURST_SINGLE;
#endif
  LL_DMA_Init(dma->port, dma->stream_index, &dma_init);

  interrupt_enable(dma->irq, DMA_PRIORITY);
  LL_DMA_EnableIT_TC(dma->port, dma->stream_index);

  port->tim = tim->instance;
  port->tim_dier_mask = dshot_tim_dier_mask(TIMER_TAG_CH(port->timer_tag));
  port->dma = dma;
#ifdef STM32G4
  const uint32_t base_cr = dma->stream->CCR & ~DMA_CCR_EN;
  port->dma_cr_output = base_cr | DMA_CCR_EN;
  port->dma_cr_input = (base_cr & ~(DMA_CCR_DIR | DMA_CCR_PSIZE | DMA_CCR_MSIZE)) |
                       DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_EN;
#else
  const uint32_t base_cr = dma->stream->CR & ~DMA_SxCR_EN;
  port->dma_cr_output = base_cr | DMA_SxCR_EN;
  port->dma_cr_input = (base_cr & ~(DMA_SxCR_DIR | DMA_SxCR_PSIZE | DMA_SxCR_MSIZE)) |
                       DMA_SxCR_PSIZE_0 | DMA_SxCR_MSIZE_0 | DMA_SxCR_EN;
#endif

  LL_TIM_EnableCounter(tim->instance);
}

HOT_DRIVER_CODE void dshot_dma_setup_output(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  const dma_stream_def_t *dma = port->dma;

  port->tim->ARR = dshot_symbol_time;
#ifdef STM32G4
  dma->stream->CPAR = (uint32_t)&port->gpio->BSRR;
  dma->stream->CMAR = (uint32_t)&dshot_output_buffer[index][0];
  dma->stream->CNDTR = DSHOT_DMA_BUFFER_SIZE;
  dma->stream->CCR = port->dma_cr_output;
#else
  dma->stream->PAR = (uint32_t)&port->gpio->BSRR;
  dma->stream->M0AR = (uint32_t)&dshot_output_buffer[index][0];
  dma->stream->NDTR = DSHOT_DMA_BUFFER_SIZE;
  dma->stream->CR = port->dma_cr_output;
#endif
  port->tim->DIER |= port->tim_dier_mask;
}

HOT_CODE void dshot_port_set_output(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  ATOMIC_BLOCK_ALL {
    port->gpio->MODER = (port->gpio->MODER & ~port->moder_mask) | port->moder_output;
  }
}

HOT_CODE void dshot_port_set_input(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  ATOMIC_BLOCK_ALL {
    port->gpio->MODER &= ~port->moder_mask;
  }
}

HOT_DRIVER_CODE void dshot_dma_setup_input(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  const dma_stream_def_t *dma = port->dma;

  port->tim->ARR = gcr_symbol_time;
#ifdef STM32G4
  dma->stream->CPAR = (uint32_t)&port->gpio->IDR;
  dma->stream->CMAR = (uint32_t)&dshot_input_buffer[dshot_input_index][index][0];
  dma->stream->CNDTR = gcr_sample_count;
  dma->stream->CCR = port->dma_cr_input;
#else
  dma->stream->PAR = (uint32_t)&port->gpio->IDR;
  dma->stream->M0AR = (uint32_t)&dshot_input_buffer[dshot_input_index][index][0];
  dma->stream->NDTR = gcr_sample_count;
  dma->stream->CR = port->dma_cr_input;
#endif
  port->tim->DIER |= port->tim_dier_mask;
}

HOT_DRIVER_CODE void dshot_dma_isr(const dma_device_t dev) {
  const dshot_gpio_port_t *port = dshot_gpio_for_device(dev);
  const dma_stream_def_t *dma = port->dma;

  dma_clear_flag_tc(dma);
#ifdef STM32G4
  dma->stream->CCR &= ~DMA_CCR_EN;
#else
  dma->stream->CR &= ~DMA_SxCR_EN;
#endif
  port->tim->DIER &= ~port->tim_dier_mask;

  dshot_phase = dshot_phase - 1;

  if (profile.motor.dshot_telemetry && dshot_phase == dshot_gpio_port_count) {
    // Output phase done: switch all active pins per port to input and start reply capture.
    for (uint32_t j = 0; j < dshot_gpio_port_count; j++) {
      dshot_port_set_input(j);
      dshot_dma_setup_input(j);
    }
  }
}
#endif
