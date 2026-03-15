/**
 * @file panda_encode.c
 * @brief Panda/canserver binary protocol encoder
 * 
 * Encodes standard and extended CAN frames into the binary format used by 
 * comma.ai Panda and compatible UDP relay servers.
 * @author sagar-koirala
 */

#include "panda_encode.h"
#include <string.h>

/**
 * @brief Internal Panda frame structure
 */
typedef struct {
    uint32_t header1;
    uint32_t header2;
    uint8_t data[8];
} panda_frame_t;

_Static_assert(sizeof(panda_frame_t) == 16, "panda_frame_t size mismatch");

#define PANDA_RTR_BIT 0x02U
#define PANDA_IDE_BIT 0x04U

/**
 * @brief Encode a CAN frame into Panda binary format
 * @param frame Source CAN frame
 * @param buffer Output byte buffer
 * @param max_len Buffer capacity
 * @return Size of encoded frame in bytes, or -1 on error
 */
int panda_encode_frame(const can_frame_t *frame, uint8_t *buffer, size_t max_len)
{
    if (max_len < sizeof(panda_frame_t)) return -1;

    panda_frame_t pf = {0};

    /* Handle Standard vs Extended IDs */
    if (frame->is_extended) {
        pf.header1 = ((frame->id & 0x1FFFFFFF) << 3) | PANDA_IDE_BIT;
    } else {
        pf.header1 = ((frame->id & 0x7FF) << 21);
    }
    
    /* Handle RTR flag */
    if (frame->is_rtr) {
        pf.header1 |= PANDA_RTR_BIT;
    }

    /* Set DLC and Copy payload */
    pf.header2 = (frame->dlc & 0x0F);

    for (int i = 0; i < frame->dlc && i < 8; i++) {
        pf.data[i] = frame->data[i];
    }

    memcpy(buffer, &pf, sizeof(pf));
    return sizeof(pf);
}
