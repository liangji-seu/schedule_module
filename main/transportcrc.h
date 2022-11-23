#ifndef TRANSPORTCRC_H
#define TRANSPORTCRC_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "transport.h"
#include <stdint.h>

#define P_HEADER   0xAA
#define P_TAIL     0x55
#define P_CTRL     0xA5
#define P_FAIL     0
#define P_SUCCESS  1

typedef struct {
    uint8_t* dataInBuf;
    int32_t  dataInLen;
    uint8_t* dataOutBuf;
    int32_t* dataOutLen;
} data_frame_t;

extern int32_t generateFrame(uint8_t* dataIn, int32_t dataInLen, uint8_t* dataOut, int32_t* dataOutLen);
extern int32_t initTransportCRC(transport_t* transport);
extern int32_t getDataFromFrame(uint8_t* dataIn, int32_t dataInLen, uint8_t* dataOut, uint32_t* dataOutLen);
extern void    printLayerHex(const char* title, uint8_t* buf, uint32_t len);
uint16_t       crc16_ibm(uint8_t* data, int32_t length);
uint16_t       crc16_ibm_step(uint16_t crc, uint8_t* data, int32_t length);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif  // TRANSPORTCRC_H
