#pragma once
#include <cstdint>
#include <cstddef>
#include "freertos/FreeRTOS.h"
typedef int esp_err_t; constexpr esp_err_t ESP_OK=0;
typedef int uart_port_t; constexpr uart_port_t UART_NUM_2=2;
enum uart_word_length_t{UART_DATA_8_BITS=3}; enum uart_parity_t{UART_PARITY_DISABLE=0};
enum uart_stop_bits_t{UART_STOP_BITS_1=1}; enum uart_hw_flowcontrol_t{UART_HW_FLOWCTRL_DISABLE=0};
enum uart_sclk_t{UART_SCLK_APB=4, UART_SCLK_DEFAULT=4};
struct uart_config_t{int baud_rate;uart_word_length_t data_bits;uart_parity_t parity;uart_stop_bits_t stop_bits;uart_hw_flowcontrol_t flow_ctrl;uint8_t rx_flow_ctrl_thresh;uart_sclk_t source_clk;struct{uint32_t allow_pd:1;uint32_t backup_before_sleep:1;}flags;};
#define UART_PIN_NO_CHANGE (-1)
esp_err_t uart_param_config(uart_port_t, const uart_config_t*);
esp_err_t uart_set_pin(uart_port_t,int,int,int,int);
esp_err_t uart_driver_install(uart_port_t,int,int,int,QueueHandle_t*,int);
esp_err_t uart_set_rx_full_threshold(uart_port_t,int);
esp_err_t uart_set_rx_timeout(uart_port_t,const uint8_t);
int uart_read_bytes(uart_port_t,void*,uint32_t,TickType_t);
esp_err_t uart_get_buffered_data_len(uart_port_t,size_t*);
int uart_write_bytes(uart_port_t,const void*,size_t);
