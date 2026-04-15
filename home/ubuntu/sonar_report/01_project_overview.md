
# Passive Sonar Detection System: STM32H7 Firmware and Technical Report

## 1. Project Overview

This project details the design and implementation of a passive sonar detection system utilizing an STM32H7 microcontroller. The system is engineered to detect and localize underwater acoustic sources by processing signals from three hydrophones. The core functionality involves acquiring analog acoustic data, performing real-time digital signal processing (DSP) to compute Time Difference of Arrival (TDOA) between hydrophone pairs, and subsequently employing multilateration algorithms to estimate the two-dimensional or three-dimensional position of the acoustic source. This report covers the complete firmware development for the STM32H7, leveraging its high-performance ADC, DMA capabilities, and the CMSIS-DSP library for efficient algorithm execution. A comprehensive technical report accompanies the firmware, documenting the system architecture, hardware-software interface, algorithmic principles, and anticipated performance characteristics.
