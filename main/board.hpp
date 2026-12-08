#pragma once

#include "controlLink/ControlLink.hpp"
#include "lidar/lidar.hpp"

// From PCB_BrainBoard.PcbDoc (CDFR2027-PAMIs-ELEC), ESP32-S3-WROOM-1 module pin in brackets
constexpr ControlLinkPins CONTROL_LINK_PINS = {
    GPIO_NUM_12, // sclk      [20] SPI_CB_CLK
    GPIO_NUM_13, // mosi      [21] SPI_CB_MOSI
    GPIO_NUM_11, // miso      [19] SPI_CB_MISO
    GPIO_NUM_10, // cs        [18] SPI_CB_CS
    GPIO_NUM_9,  // handshake [17] SPI_CB_Handshake
};

constexpr LidarPins LIDAR_PINS = {
    GPIO_NUM_18, // tx [11] TX_LIDAR
    GPIO_NUM_17, // rx [10] RX_LIDAR
};
