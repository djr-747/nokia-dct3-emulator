#ifndef DCT3_DARWIN_ENDIAN_H
#define DCT3_DARWIN_ENDIAN_H

#include <libkern/OSByteOrder.h>

#define htobe16(value) OSSwapHostToBigInt16(value)
#define htobe32(value) OSSwapHostToBigInt32(value)
#define be16toh(value) OSSwapBigToHostInt16(value)
#define le16toh(value) OSSwapLittleToHostInt16(value)

#endif
