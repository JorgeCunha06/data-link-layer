// RCOM 2026/2027
//
// Application layer protocol implementation

#include "application_layer.h"
#include "link_layer.h"

#include <stdio.h>
#include <string.h>

// Packet control field (C)
#define C_DATA      2
#define C_START     1
#define C_END       3

// TLV types in control packets
#define T_SIZE      0
#define T_NAME      1

// Data packet header: C | L2 | L1
#define DATA_HEADER 3
#define MAX_DATA    (MAX_PAYLOAD_SIZE - DATA_HEADER)

#define MAX_NAME    256

// Builds a control packet: C | T1 L1 V1 (size) | T2 L2 V2 (name).
// Returns the packet length.
static int buildControlPacket(unsigned char *pkt, unsigned char c,
                              long fileSize, const char *name)
{
    int idx = 0;
    pkt[idx++] = c;

    // File size: minimum number of bytes, big-endian
    unsigned char tmp[sizeof(long)];
    int n = 0;
    long v = fileSize;
    do
    {
        tmp[n++] = v & 0xFF;
        v >>= 8;
    } while (v > 0);

    pkt[idx++] = T_SIZE;
    pkt[idx++] = n;
    for (int i = n - 1; i >= 0; i--) pkt[idx++] = tmp[i];

    // File name (without the terminating '\0')
    int nameLen = strlen(name);
    if (nameLen > 255) nameLen = 255;
    pkt[idx++] = T_NAME;
    pkt[idx++] = nameLen;
    memcpy(pkt + idx, name, nameLen);
    idx += nameLen;

    return idx;
}

// Parses a control packet. Returns 0 on success, -1 if malformed.
static int parseControlPacket(const unsigned char *pkt, int len,
                              long *fileSize, char *name, int nameMax)
{
    int idx = 1;            // skip C
    *fileSize = -1;
    name[0] = '\0';

    while (idx + 2 <= len)
    {
        unsigned char t = pkt[idx++];
        unsigned char l = pkt[idx++];
        if (idx + l > len) return -1;

        if (t == T_SIZE)
        {
            if (l > sizeof(long)) return -1;
            long v = 0;
            for (int i = 0; i < l; i++) v = (v << 8) | pkt[idx + i];
            *fileSize = v;
        }
        else if (t == T_NAME)
        {
            int n = (l < nameMax - 1) ? l : nameMax - 1;
            memcpy(name, pkt + idx, n);
            name[n] = '\0';
        }
        idx += l;
    }

    return (*fileSize >= 0) ? 0 : -1;
}

// Sends START, the file in DATA packets, and END. Returns 0 on success.
static int sendFile(FILE *f, const char *filename)
{
    unsigned char packet[MAX_PAYLOAD_SIZE];

    fseek(f, 0, SEEK_END);
    long fileSize = ftell(f);
    fseek(f, 0, SEEK_SET);

    // Send only the base name, not the path
    const char *name = strrchr(filename, '/');
    name = name ? name + 1 : filename;

    int len = buildControlPacket(packet, C_START, fileSize, name);
    if (llSend(packet, len) < 0) return -1;

    size_t n;
    packet[0] = C_DATA;
    while ((n = fread(packet + DATA_HEADER, 1, MAX_DATA, f)) > 0)
    {
        packet[1] = n >> 8;         // L2
        packet[2] = n & 0xFF;       // L1
        if (llSend(packet, DATA_HEADER + n) < 0) return -1;
    }
    if (ferror(f)) return -1;

    len = buildControlPacket(packet, C_END, fileSize, name);
    if (llSend(packet, len) < 0) return -1;

    return 0;
}

// Receives packets until END, writing DATA to the output file.
// Returns 0 if the file was received intact.
static int receiveFile(const char *filename)
{
    unsigned char packet[MAX_PAYLOAD_SIZE + 1];
    FILE *f = NULL;
    long startSize = -1, received = 0;
    char startName[MAX_NAME] = "";
    int ret = -1;

    while (1)
    {
        int len = llReceive(packet);
        if (len < 0)
        {
            printf("llReceive failed.\n");
            break;
        }
        if (len == 0) continue;

        if (packet[0] == C_START)
        {
            if (f != NULL) continue;    // Ignore a repeated START
            if (parseControlPacket(packet, len, &startSize, startName, MAX_NAME) < 0)
            {
                printf("Invalid START packet.\n");
                break;
            }
            f = fopen(filename, "wb");
            if (f == NULL)
            {
                perror("fopen");
                break;
            }
            printf("Receiving '%s' (%ld bytes) into '%s'\n", startName, startSize, filename);
        }
        else if (packet[0] == C_DATA)
        {
            if (f == NULL || len < DATA_HEADER)
            {
                printf("Unexpected DATA packet.\n");
                break;
            }
            int k = 256 * packet[1] + packet[2];
            if (k != len - DATA_HEADER)
            {
                printf("DATA packet size mismatch (declared %d, got %d).\n", k, len - DATA_HEADER);
                break;
            }
            fwrite(packet + DATA_HEADER, 1, k, f);
            received += k;
        }
        else if (packet[0] == C_END)
        {
            long endSize;
            char endName[MAX_NAME];
            if (f == NULL || parseControlPacket(packet, len, &endSize, endName, MAX_NAME) < 0)
            {
                printf("Invalid END packet.\n");
                break;
            }
            if (endSize != startSize || strcmp(endName, startName) != 0)
            {
                printf("END packet differs from START packet.\n");
                break;
            }
            if (received != startSize)
            {
                printf("File size mismatch (expected %ld, received %ld).\n", startSize, received);
                break;
            }
            ret = 0;
            break;
        }
        else
        {
            printf("Unknown packet type %d.\n", packet[0]);
            break;
        }
    }

    if (f != NULL) fclose(f);
    return ret;
}

void applicationLayer(const char *serialPort, const char *role, int baudRate,
                      int nTries, int timeout, const char *filename)
{
    LinkLayer llParameters = {
        .baudRate = baudRate,
        .nRetransmissions = nTries,
        .timeout = timeout,
    };
    strcpy(llParameters.serialPort, serialPort);

    if (strcmp(role, "tx") == 0)
    {
        FILE *f = fopen(filename, "rb");
        if (f == NULL)
        {
            perror("fopen");
            return;
        }

        if (llOpenTx(llParameters) < 0)
        {
            printf("llOpenTx failed.\n");
            fclose(f);
            return;
        }

        int ret = sendFile(f, filename);
        fclose(f);

        if (llCloseTx() < 0) ret = -1;

        printf(ret == 0 ? "File sent successfully.\n" : "File transfer failed.\n");
    }
    else if (strcmp(role, "rx") == 0)
    {
        if (llOpenRx(llParameters) < 0)
        {
            printf("llOpenRx failed.\n");
            return;
        }

        int ret = receiveFile(filename);

        if (llCloseRx() < 0) ret = -1;

        printf(ret == 0 ? "File received successfully.\n" : "File transfer failed.\n");
    }
    else
    {
        printf("Invalid role: %s. Must be 'tx' or 'rx'.\n", role);
        return;
    }
}