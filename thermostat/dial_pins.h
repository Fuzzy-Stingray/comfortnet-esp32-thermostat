#pragma once
// M5Stack Dial v1.1: ComfortNet RS-485 module on Port B (black Grove).
//   Port B pin 1 (yellow) = GPIO1 -> input  = module TXD
//   Port B pin 2 (white)  = GPIO2 -> output = module RXD
// Must be listed BEFORE comfortnet_node.h in `includes:`.
#define CTN_TX_GPIO 2
#define CTN_RX_GPIO 1
