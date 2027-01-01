#ifndef DCT3_HOST_FAX_H
#define DCT3_HOST_FAX_H

#include "host/v110.h"

/* Local receiving Group 3 endpoint. Each exchange spans 20 ms on
 * the synchronous 9.6 kbit/s bearer. One receiver per call. */
typedef struct FaxPeer FaxPeer;

FaxPeer *fax_peer_create(const char *path, bool log);
void fax_peer_receive(FaxPeer *peer, const uint8_t data[V110_USER_BITS]);
void fax_peer_send(FaxPeer *peer, uint8_t data[V110_USER_BITS]);
void fax_peer_close(FaxPeer **slot);

#endif
