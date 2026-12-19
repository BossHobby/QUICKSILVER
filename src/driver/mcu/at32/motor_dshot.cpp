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

void dshot_init_gpio_port(dshot_gpio_port_t *port) {
  const timer_def_t *tim = &timer_defs[TIMER_TAG_TIM(port->timer_tag)];

  rcc_enable(tim->rcc);

  // setup timer to 1/3 of the full bit time
  tmr_base_init(tim->instance, dshot_symbol_time, 0);
  tmr_clock_source_div_set(tim->instance, TMR_CLOCK_DIV1);
  tmr_cnt_dir_set(tim->instance, TMR_COUNT_UP);
  tmr_period_buffer_enable(tim->instance, TRUE);

  tmr_output_config_type tim_oc_init;
  tmr_output_default_para_init(&tim_oc_init);
  tim_oc_init.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
  tim_oc_init.oc_idle_state = TRUE;
  tim_oc_init.oc_polarity = TMR_OUTPUT_ACTIVE_LOW;
  tim_oc_init.oc_output_state = TRUE;

  const tmr_channel_select_type ch = (tmr_channel_select_type)timer_channel_val(TIMER_TAG_CH(port->timer_tag));
  tmr_output_channel_config(tim->instance, ch, &tim_oc_init);
  tmr_output_channel_buffer_enable(tim->instance, ch, TRUE);

  const dma_stream_def_t *dma = &dma_stream_defs[target.dma[port->dma_device].dma];
  dma_enable_rcc(dma);

  dma_reset(dma->stream);
  dmamux_init(dma->mux, (dmamux_requst_id_sel_type)target.dma[port->dma_device].request);

  dma_init_type init;
  init.peripheral_base_addr = 0x0; // overwritten later
  init.memory_base_addr = 0x0;     // overwritten later
  init.direction = DMA_DIR_MEMORY_TO_PERIPHERAL;
  init.buffer_size = DSHOT_DMA_BUFFER_SIZE;
  init.peripheral_inc_enable = FALSE;
  init.memory_inc_enable = TRUE;
  init.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_WORD;
  init.memory_data_width = DMA_MEMORY_DATA_WIDTH_WORD;
  init.loop_mode_enable = FALSE;
  init.priority = DMA_PRIORITY_VERY_HIGH;
  dma_init(dma->stream, &init);
  dma_interrupt_enable(dma->stream, DMA_FDT_INT, TRUE);

  interrupt_enable(dma->irq, DMA_PRIORITY);

  port->tim = tim->instance;
  port->dma = dma;

  tmr_counter_enable(tim->instance, TRUE);
}

void dshot_dma_setup_output(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  const dma_stream_def_t *dma = port->dma;

  tmr_period_value_set(port->tim, dshot_symbol_time);
  dma->stream->ctrl_bit.dtd = 1; // DMA_DIR_MEMORY_TO_PERIPHERAL
  dma->stream->ctrl_bit.mwidth = DMA_MEMORY_DATA_WIDTH_WORD;
  dma->stream->ctrl_bit.pwidth = DMA_PERIPHERAL_DATA_WIDTH_WORD;
  dma->stream->paddr = (uint32_t)(&port->gpio->scr);
  dma->stream->maddr = (uint32_t)(&dshot_output_buffer[index][0]);
  dma->stream->dtcnt_bit.cnt = DSHOT_DMA_BUFFER_SIZE;

  dma_channel_enable(dma->stream, TRUE);
  timer_enable_dma_request(TIMER_TAG_TIM(port->timer_tag), TIMER_TAG_CH(port->timer_tag), true);
}

HOT_CODE void dshot_port_set_output(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  ATOMIC_BLOCK_ALL {
    port->gpio->cfgr = (port->gpio->cfgr & ~port->moder_mask) | port->moder_output;
  }
}

HOT_CODE void dshot_port_set_input(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  ATOMIC_BLOCK_ALL {
    port->gpio->cfgr &= ~port->moder_mask;
  }
}

void dshot_dma_setup_input(uint32_t index) {
  const dshot_gpio_port_t *port = &dshot_gpio_ports[index];
  const dma_stream_def_t *dma = port->dma;

  tmr_period_value_set(port->tim, gcr_symbol_time);
  dma->stream->ctrl_bit.dtd = 0; // DMA_DIR_PERIPHERAL_TO_MEMORY
  dma->stream->ctrl_bit.mwidth = DMA_MEMORY_DATA_WIDTH_HALFWORD;
  dma->stream->ctrl_bit.pwidth = DMA_PERIPHERAL_DATA_WIDTH_HALFWORD;
  dma->stream->paddr = (uint32_t)(&port->gpio->idt);
  dma->stream->maddr = (uint32_t)(&dshot_input_buffer[dshot_input_index][index][0]);
  dma->stream->dtcnt_bit.cnt = gcr_sample_count;

  dma_channel_enable(dma->stream, TRUE);
  timer_enable_dma_request(TIMER_TAG_TIM(port->timer_tag), TIMER_TAG_CH(port->timer_tag), true);
}

void dshot_dma_isr(const dma_device_t dev) {
  const dshot_gpio_port_t *port = dshot_gpio_for_device(dev);
  const dma_stream_def_t *dma = port->dma;

  dma_clear_flag_tc(dma);
  dma_channel_enable(dma->stream, FALSE);

  timer_enable_dma_request(TIMER_TAG_TIM(port->timer_tag), TIMER_TAG_CH(port->timer_tag), false);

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
