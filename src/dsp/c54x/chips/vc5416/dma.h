#ifndef DCT3_VC5416_DMA_H
#define DCT3_VC5416_DMA_H

#include "vc5416.h"

uint16_t vc5416_dma_read(Vc5416 *chip, uint16_t address);
void vc5416_dma_write(Vc5416 *chip, uint16_t address, uint16_t old, uint16_t value);

#endif
