#pragma once
#include "configuration.h"
#if defined(T_DECK) && defined(USE_PACKET_API) && defined(VIEW_320x240)
#define TDECK_PHONE_MODE 1
#include "mesh/generated/meshtastic/mesh.pb.h"

namespace TDeckPhone
{
bool poll();
bool ownsAPI();
void rememberLocal(const meshtastic_MeshPacket &packet);
bool incoming(const meshtastic_MeshPacket &packet);
void outgoing(const meshtastic_MeshPacket &packet, bool fromPhone);
bool next(meshtastic_MeshPacket &packet);
}
#endif
