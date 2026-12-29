// RCOM 2026/2027
//
// Link layer protocol implementation

#include "link_layer.h"
#include "serial_port.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

// MISC
#define _POSIX_SOURCE   1 // POSIX compliant source
#define BUF_SIZE        256

#define FLAG    0x7E
#define A_TX    0x03
#define A_RX    0x01
#define C_SET   0x03
#define C_UA    0x07
#define C_DISC  0x0B
#define ESC     0x7D
#define C_RR0   0xAA
#define C_RR1   0xAB
#define C_REJ0  0x54
#define C_REJ1  0x55

typedef enum {
    START,      // Waiting for the first FLAG
    FLAG_RCV,   // FLAG received, waiting for A
    A_RCV,      // A received, waiting for C
    C_RCV,      // C received, waiting for BCC1
    BCC_OK,     // BCC1 correct, waiting for closing FLAG (supervision frames)
    DATA_RCV,   // Reading the data field of an I frame
    STOP_STATE  // Full frame validated
} LinkState;

static LinkLayer params;    // Copy of the link layer parameters
static int txNs = 0;        // Ns of the next I frame the Tx sends
static int rxNs = 0;        // Ns of the I frame the Rx expects

int alarmEnabled = FALSE;
int alarmCount = 0;

// Runs whenever SIGALRM is received.
void alarmHandler(int signal)
{
    alarmEnabled = FALSE;
    alarmCount++;

    printf("Alarm #%d received\n", alarmCount);
}

// Sends a supervision frame (UA/RR/REJ) as a reply from the receiver.
static void sendSupFrame(unsigned char c)
{
    unsigned char f[5] = {FLAG, A_TX, c, A_TX ^ c, FLAG};
    writeBytesSerialPort(f, 5);
}

// Appends b to out[idx], applying byte stuffing. Returns the new idx.
static int stuffByte(unsigned char *out, int idx, unsigned char b)
{
    if (b == FLAG || b == ESC)
    {
        out[idx++] = ESC;
        out[idx++] = b ^ 0x20;
    }
    else
    {
        out[idx++] = b;
    }
    return idx;
}

////////////////////////////////////////////////
// LLOPEN
////////////////////////////////////////////////
int llOpenTx(LinkLayer llParameters)
{
    params = llParameters;

    if (openSerialPort(params.serialPort, params.baudRate) < 0)
    {
        perror("openSerialPort");
        return -1;
    }

    printf("Serial port %s opened\n", params.serialPort);

    // Build SET = [FLAG, A_TX, C_SET, BCC1, FLAG]
    unsigned char set_frame[5];
    set_frame[0] = FLAG;
    set_frame[1] = A_TX;
    set_frame[2] = C_SET;
    set_frame[3] = set_frame[1] ^ set_frame[2];
    set_frame[4] = FLAG;

    alarmCount = 0;
    alarmEnabled = FALSE;

    struct sigaction act = {0};
    act.sa_handler = &alarmHandler;
    if (sigaction(SIGALRM, &act, NULL) == -1)
    {
        perror("sigaction");
        closeSerialPort();
        return -1;
    }

    LinkState state = START;
    unsigned char byte;

    while (state != STOP_STATE && alarmCount < params.nRetransmissions)
    {
        // (Re)send SET when no alarm is pending
        if (alarmEnabled == FALSE)
        {
            int bytes = writeBytesSerialPort(set_frame, 5);
            printf("SET frame sent (%d bytes) -> attempt %d/%d\n", bytes, alarmCount + 1, params.nRetransmissions);
            alarmEnabled = TRUE;
            alarm(params.timeout);
            state = START;
        }

        if (readByteSerialPort(&byte) > 0)
        {
            switch (state)
            {
                case START:
                    if (byte == FLAG) state = FLAG_RCV;
                    break;
                case FLAG_RCV:
                    if (byte == A_TX) state = A_RCV;
                    else if (byte != FLAG) state = START;
                    break;
                case A_RCV:
                    if (byte == C_UA) state = C_RCV;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case C_RCV:
                    if (byte == (A_TX ^ C_UA)) state = BCC_OK;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case BCC_OK:
                    if (byte == FLAG) state = STOP_STATE;
                    else state = START;
                    break;
                default:
                    break;
            }
        }
    }

    alarm(0);

    if (state != STOP_STATE)
    {
        printf("Failed to establish connection after %d attempts.\n", alarmCount);
        closeSerialPort();
        return -1;
    }

    printf("UA frame received successfully! Connection established.\n");

    return 0;
}

int llOpenRx(LinkLayer llParameters)
{
    params = llParameters;

    if (openSerialPort(params.serialPort, params.baudRate) < 0)
    {
        perror("openSerialPort");
        return -1;
    }

    printf("Serial port %s opened\n", params.serialPort);

    LinkState state = START;
    unsigned char byte;

    while (state != STOP_STATE)
    {
        if (readByteSerialPort(&byte) > 0)
        {
            switch (state)
            {
                case START:
                    if (byte == FLAG) state = FLAG_RCV;
                    break;
                case FLAG_RCV:
                    if (byte == A_TX) state = A_RCV;
                    else if (byte != FLAG) state = START;
                    break;
                case A_RCV:
                    if (byte == C_SET) state = C_RCV;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case C_RCV:
                    if (byte == (A_TX ^ C_SET)) state = BCC_OK;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case BCC_OK:
                    if (byte == FLAG) state = STOP_STATE;
                    else state = START;
                    break;
                default:
                    break;
            }
        }
    }

    printf("SET frame received successfully!\n");

    // UA is a reply from the receiver, so A = A_TX
    sendSupFrame(C_UA);
    printf("UA frame sent. Connection established.\n");

    return 0;
}

////////////////////////////////////////////////
// LLSEND
////////////////////////////////////////////////
int llSend(const unsigned char *buf, int bufSize)
{
    // Reject packets larger than the maximum payload
    if (bufSize < 0 || bufSize > MAX_PAYLOAD_SIZE) return -1;

    // Worst case: every data byte doubles, plus header, BCC2 and final FLAG
    unsigned char frame[2 * MAX_PAYLOAD_SIZE + 8];

    // Build I frame: FLAG | A | C | BCC1 | data (stuffed) | BCC2 (stuffed) | FLAG
    int idx = 0;
    frame[idx++] = FLAG;
    frame[idx++] = A_TX;
    frame[idx++] = txNs ? 0x80 : 0x00;
    frame[idx++] = A_TX ^ frame[2];

    unsigned char bcc2 = 0;
    for (int i = 0; i < bufSize; i++)
    {
        bcc2 ^= buf[i];                 // BCC2 uses the original bytes
        idx = stuffByte(frame, idx, buf[i]);
    }
    idx = stuffByte(frame, idx, bcc2);
    frame[idx++] = FLAG;


    int tries = 0;
    while (tries < params.nRetransmissions)
    {
        writeBytesSerialPort(frame, idx);
        tries++;
        printf("[TX] Frame Ns=%d sent (attempt %d/%d)\n", txNs, tries, params.nRetransmissions);
        alarmEnabled = TRUE;
        alarm(params.timeout);

        unsigned char expectedRR  = (txNs == 0) ? C_RR1  : C_RR0;
        unsigned char expectedREJ = (txNs == 0) ? C_REJ0 : C_REJ1;

        LinkState state = START;
        unsigned char byte, cRcv = 0;
        int accepted = FALSE, retransmitNow = FALSE;

        while (alarmEnabled && !accepted && !retransmitNow)
        {
            if (readByteSerialPort(&byte) <= 0) continue;

            switch (state)
            {
                case START:
                    if (byte == FLAG) state = FLAG_RCV;
                    break;
                case FLAG_RCV:
                    if (byte == A_TX) state = A_RCV;
                    else if (byte != FLAG) state = START;
                    break;
                case A_RCV:
                    if (byte == C_RR0 || byte == C_RR1 || byte == C_REJ0 || byte == C_REJ1)
                    {
                        cRcv = byte;
                        state = C_RCV;
                    }
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case C_RCV:
                    if (byte == (A_TX ^ cRcv)) state = BCC_OK;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case BCC_OK:
                    if (byte == FLAG)
                    {
                        if (cRcv == expectedRR)
                            accepted = TRUE;
                        else if (cRcv == expectedREJ)
                            retransmitNow = TRUE;
                        else
                        {
                            // Stale RR/REJ from an earlier frame: ignore it
                            // and keep waiting for the real reply
                            printf("[TX] Stale reply 0x%02X ignored\n", cRcv);
                            state = FLAG_RCV;   // this FLAG may open the next frame
                        }
                    }
                    else state = START;
                    break;
                default:
                    break;
            }
        }

        alarm(0);
        alarmEnabled = FALSE;

        if (accepted)
        {
            printf("[TX] RR received: frame accepted after %d attempt(s)\n", tries);
            txNs ^= 1;
            return bufSize;
        }
        if (retransmitNow)
            printf("[TX] REJ (0x%02X) -> retransmitting immediately (attempt %d/%d failed)\n", cRcv, tries, params.nRetransmissions);
        else
            printf("[TX] TIMEOUT -> retransmitting frame Ns=%d (attempt %d/%d failed)\n", txNs, tries, params.nRetransmissions);
    }

    printf("[TX] FAILURE: all %d attempts used up\n", params.nRetransmissions);
    return -1;
}

////////////////////////////////////////////////
// LLRECEIVE
////////////////////////////////////////////////
// The caller's buffer must hold the packet plus 1 extra byte (BCC2).
int llReceive(unsigned char *packet)
{
    LinkState state = START;
    unsigned char byte, cRcv = 0;
    int idx = 0, escape = FALSE;

    while (1)
    {
        if (readByteSerialPort(&byte) <= 0) continue;

        switch (state)
        {
            case START:
                if (byte == FLAG) state = FLAG_RCV;
                break;
            case FLAG_RCV:
                if (byte == A_TX) state = A_RCV;
                else if (byte != FLAG) state = START;
                break;
            case A_RCV:
                // I0, I1, or a repeated SET (our UA may have been lost)
                if (byte == 0x00 || byte == 0x80 || byte == C_SET)
                {
                    cRcv = byte;
                    state = C_RCV;
                }
                else if (byte == FLAG) state = FLAG_RCV;
                else state = START;
                break;
            case C_RCV:
                if (byte == (A_TX ^ cRcv))
                {
                    if (cRcv == C_SET) state = BCC_OK;
                    else
                    {
                        printf("[RX] Start of I frame Ns=%d (expected Ns=%d)\n", cRcv == 0x80, rxNs);
                        state = DATA_RCV;
                        idx = 0;
                        escape = FALSE;
                    }
                }
                else if (byte == FLAG) state = FLAG_RCV;
                else state = START;
                break;
            case BCC_OK:    // Only reached by a repeated SET
                if (byte == FLAG)
                {
                    sendSupFrame(C_UA);
                    state = FLAG_RCV;
                }
                else state = START;
                break;
            case DATA_RCV:
                // The buffer holds at most MAX_PAYLOAD_SIZE data bytes + BCC2.
                // If a byte would overflow it, the frame is garbage
                if ((escape || (byte != ESC && byte != FLAG)) &&
                    idx >= MAX_PAYLOAD_SIZE + 1)
                {
                    printf("[RX] Buffer overflow -> frame discarded\n");
                    state = START;
                    escape = FALSE;
                    idx = 0;
                }
                else if (escape)
                {
                    packet[idx++] = byte ^ 0x20;    // Destuffing
                    escape = FALSE;
                }
                else if (byte == ESC) escape = TRUE;
                else if (byte != FLAG) packet[idx++] = byte;
                else
                {
                    // End of frame: last stored byte is BCC2
                    if (idx < 1)
                    {
                        state = FLAG_RCV;           // Empty frame, ignore
                        break;
                    }

                    int ns = (cRcv == 0x80);
                    int dataLen = idx - 1;
                    unsigned char bcc2 = 0;
                    for (int i = 0; i < dataLen; i++) bcc2 ^= packet[i];
                    int bccOk = (bcc2 == packet[dataLen]);

                    if (bccOk && ns == rxNs)
                    {
                        // New and correct: accept and ask for the next one
                        printf("[RX] Frame accepted\n");
                        rxNs ^= 1;
                        sendSupFrame(rxNs ? C_RR1 : C_RR0);
                        return dataLen;
                    }
                    else if (!bccOk && ns == rxNs)
                    {
                        // New but corrupted data: reject
                        printf("[RX] Corrupted byte(s): wrong BCC2 -> sending REJ\n");
                        sendSupFrame(rxNs ? C_REJ1 : C_REJ0);
                    }
                    else
                    {
                        // Duplicate: discard data but acknowledge again
                        printf("[RX] DUPLICATE frame (Ns=%d, expected %d) -> discarded, resending RR\n", ns, rxNs);
                        sendSupFrame(rxNs ? C_RR1 : C_RR0);
                    }
                    state = FLAG_RCV;
                }
                break;
            default:
                break;
        }
    }
}

////////////////////////////////////////////////
// LLCLOSE
////////////////////////////////////////////////
int llCloseTx()
{
    // Build DISC = [FLAG, A_TX, C_DISC, BCC1, FLAG]
    unsigned char disc_frame[5];
    disc_frame[0] = FLAG;
    disc_frame[1] = A_TX;
    disc_frame[2] = C_DISC;
    disc_frame[3] = disc_frame[1] ^ disc_frame[2];
    disc_frame[4] = FLAG;

    alarmCount = 0;
    alarmEnabled = FALSE;

    LinkState state = START;
    unsigned char byte;

    while (state != STOP_STATE && alarmCount < params.nRetransmissions)
    {
        // (Re)send DISC when no alarm is pending
        if (alarmEnabled == FALSE)
        {
            int bytes = writeBytesSerialPort(disc_frame, 5);
            printf("DISC frame sent (%d bytes) -> attempt %d/%d\n", bytes, alarmCount + 1, params.nRetransmissions);
            alarmEnabled = TRUE;
            alarm(params.timeout);
            state = START;
        }

        // Wait for the Rx's DISC: A = A_RX (command sent by the receiver)
        if (readByteSerialPort(&byte) > 0)
        {
            switch (state)
            {
                case START:
                    if (byte == FLAG) state = FLAG_RCV;
                    break;
                case FLAG_RCV:
                    if (byte == A_RX) state = A_RCV;
                    else if (byte != FLAG) state = START;
                    break;
                case A_RCV:
                    if (byte == C_DISC) state = C_RCV;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case C_RCV:
                    if (byte == (A_RX ^ C_DISC)) state = BCC_OK;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case BCC_OK:
                    if (byte == FLAG) state = STOP_STATE;
                    else state = START;
                    break;
                default:
                    break;
            }
        }
    }

    alarm(0);

    if (state != STOP_STATE)
    {
        printf("Failed to close connection after %d attempts.\n", alarmCount);
        closeSerialPort();
        return -1;
    }

    printf("DISC frame received.\n");

    // Build UA = [FLAG, A_RX, C_UA, BCC1, FLAG]
    unsigned char ua_frame[5];
    ua_frame[0] = FLAG;
    ua_frame[1] = A_RX;
    ua_frame[2] = C_UA;
    ua_frame[3] = ua_frame[1] ^ ua_frame[2];
    ua_frame[4] = FLAG;

    int bytes = writeBytesSerialPort(ua_frame, 5);
    printf("UA frame sent (%d bytes). Connection closed.\n", bytes);

    sleep(1);

    if (closeSerialPort() < 0)
    {
        perror("closeSerialPort");
        return -1;
    }

    return 0;
}

int llCloseRx()
{
    struct sigaction act = {0};
    act.sa_handler = &alarmHandler;
    if (sigaction(SIGALRM, &act, NULL) == -1)
    {
        perror("sigaction");
        closeSerialPort();
        return -1;
    }

    LinkState state = START;
    unsigned char byte;

    // Wait for the Tx's DISC: A = A_TX (command sent by the transmitter)
    while (state != STOP_STATE)
    {
        if (readByteSerialPort(&byte) > 0)
        {
            switch (state)
            {
                case START:
                    if (byte == FLAG) state = FLAG_RCV;
                    break;
                case FLAG_RCV:
                    if (byte == A_TX) state = A_RCV;
                    else if (byte != FLAG) state = START;
                    break;
                case A_RCV:
                    if (byte == C_DISC) state = C_RCV;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case C_RCV:
                    if (byte == (A_TX ^ C_DISC)) state = BCC_OK;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case BCC_OK:
                    if (byte == FLAG) state = STOP_STATE;
                    else state = START;
                    break;
                default:
                    break;
            }
        }
    }

    printf("DISC frame received.\n");

    // Build DISC = [FLAG, A_RX, C_DISC, BCC1, FLAG]
    unsigned char disc_frame[5];
    disc_frame[0] = FLAG;
    disc_frame[1] = A_RX;
    disc_frame[2] = C_DISC;
    disc_frame[3] = disc_frame[1] ^ disc_frame[2];
    disc_frame[4] = FLAG;

    alarmCount = 0;
    alarmEnabled = FALSE;
    state = START;

    while (state != STOP_STATE && alarmCount < params.nRetransmissions)
    {
        // (Re)send DISC when no alarm is pending
        if (alarmEnabled == FALSE)
        {
            int bytes = writeBytesSerialPort(disc_frame, 5);
            printf("DISC frame sent (%d bytes) -> attempt %d/%d\n", bytes, alarmCount + 1, params.nRetransmissions);
            alarmEnabled = TRUE;
            alarm(params.timeout);
            state = START;
        }

        // Wait for the final UA: A = A_RX (reply sent by the transmitter)
        if (readByteSerialPort(&byte) > 0)
        {
            switch (state)
            {
                case START:
                    if (byte == FLAG) state = FLAG_RCV;
                    break;
                case FLAG_RCV:
                    if (byte == A_RX) state = A_RCV;
                    else if (byte != FLAG) state = START;
                    break;
                case A_RCV:
                    if (byte == C_UA) state = C_RCV;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case C_RCV:
                    if (byte == (A_RX ^ C_UA)) state = BCC_OK;
                    else if (byte == FLAG) state = FLAG_RCV;
                    else state = START;
                    break;
                case BCC_OK:
                    if (byte == FLAG) state = STOP_STATE;
                    else state = START;
                    break;
                default:
                    break;
            }
        }
    }

    alarm(0);

    if (state != STOP_STATE)
    {
        printf("Failed to receive UA after %d attempts.\n", alarmCount);
        closeSerialPort();
        return -1;
    }

    printf("UA frame received. Connection closed.\n");

    if (closeSerialPort() < 0)
    {
        perror("closeSerialPort");
        return -1;
    }

    return 0;
}