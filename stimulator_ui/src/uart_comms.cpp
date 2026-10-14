/**
 * uart_comms.cpp
 *
 * Implementation of uart packet helpers declared in uart_comms.h
 */
#include "Arduino.h"
#include "uart_comms.h"


//--------------------------------------------------------------------------------------------------
// Function Declarations
//--------------------------------------------------------------------------------------------------
// Compute simple XOR checksum — include payload type and length in CRC
uint8_t computeCRC(UART_MSG_TYPE messageType, PAYLOAD_TYPE payloadType, const uint8_t *payload, uint8_t len) {
    uint8_t crc = (uint8_t)messageType;
    crc ^= (uint8_t)payloadType;
    crc ^= len;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= payload[i];
    }
    return crc;
}

// Build UART packet according to protocol
// Packet layout: [START][MSG_TYPE][PAYLOAD_TYPE][LENGTH][PAYLOAD...][CRC][END]
String buildPacket(UART_MSG_TYPE messageType, const uint8_t *payload, size_t length, PAYLOAD_TYPE payloadType) {
    String packet = "";
    packet.reserve(7 + length);

    packet += (char)UART_START_BYTE;
    packet += (char)messageType;
    packet += (char)payloadType;
    packet += (char)length;

    for (size_t i = 0; i < length; i++) {
        packet += (char)payload[i];
    }

    uint8_t crc = computeCRC(messageType, payloadType, payload, (uint8_t)length);
    packet += (char)crc;

    packet += (char)UART_END_BYTE;

    return packet;
}

// Build packet from a 32-bit signed integer (big-endian int32 payload)
String buildPacket(UART_MSG_TYPE messageType, int32_t value) {
    // Enforce protocol types: UPDATE_WIDTH expects int32_t payloads.
    // If caller passes the wrong typed overload for a reserved message type,
    // return an empty String to indicate error (caller should handle/report).
    if (messageType == UART_MSG_UPDATE_AMP) {
        return String("");
    }
    uint8_t payload[4];
    payload[0] = (uint8_t)((value >> 24) & 0xFF);
    payload[1] = (uint8_t)((value >> 16) & 0xFF);
    payload[2] = (uint8_t)((value >> 8) & 0xFF);
    payload[3] = (uint8_t)(value & 0xFF);
    return buildPacket(messageType, payload, 4, PAYLOAD_INT32);
}

// Build packet from a 32-bit float (IEEE-754) serialized as big-endian
String buildPacket(UART_MSG_TYPE messageType, float value) {
    // Enforce protocol types: UPDATE_AMP expects float payloads.
    // If caller passes the wrong typed overload for a reserved message type,
    // return an empty String to indicate error (caller should handle/report).
    if (messageType == UART_MSG_UPDATE_WIDTH) {
        return String("");
    }
    // Reinterpret float bits as uint32_t
    uint32_t u;
    memcpy(&u, &value, sizeof(u));
    uint8_t payload[4];
    payload[0] = (uint8_t)((u >> 24) & 0xFF);
    payload[1] = (uint8_t)((u >> 16) & 0xFF);
    payload[2] = (uint8_t)((u >> 8) & 0xFF);
    payload[3] = (uint8_t)(u & 0xFF);
    return buildPacket(messageType, payload, 4, PAYLOAD_FLOAT32);
}

// -----------------------------------------------------------------------------
// Payload parsing helper (shared by control and stim sketches)
// -----------------------------------------------------------------------------
bool parsePayloadValue(const uint8_t *payload,
                       size_t payloadLen,
                       PAYLOAD_TYPE pType,
                       float *outFloat,
                       int32_t *outInt) {
    if (!payload || payloadLen == 0) return false;

    // Check if payload looks like ASCII numeric
    bool looksAscii = true;
    for (size_t i = 0; i < payloadLen; ++i) {
        char c = (char)payload[i];
        if (!((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E')) {
            looksAscii = false;
            break;
        }
    }

    // If no type or raw bytes, attempt ASCII parse
    if (pType == PAYLOAD_NONE || pType == PAYLOAD_BYTES) {
        if (looksAscii) {
            char tmp[UART_MAX_PAYLOAD + 1];
            size_t copyLen = (payloadLen < UART_MAX_PAYLOAD) ? payloadLen : UART_MAX_PAYLOAD;
            memcpy(tmp, payload, copyLen);
            tmp[copyLen] = '\0';
            if (outFloat) *outFloat = (float)atof(tmp);
            if (outInt) *outInt = (int32_t)atol(tmp);
            return true;
        }
        return false;
    }

    if (pType == PAYLOAD_FLOAT32) {
        if (looksAscii) {
            char tmp[UART_MAX_PAYLOAD + 1];
            size_t copyLen = (payloadLen < UART_MAX_PAYLOAD) ? payloadLen : UART_MAX_PAYLOAD;
            memcpy(tmp, payload, copyLen);
            tmp[copyLen] = '\0';
            float v = (float)atof(tmp);
            if (outFloat) *outFloat = v;
            if (outInt) *outInt = (int32_t)roundf(v);
            return true;
        } else if (payloadLen >= 4) {
            uint32_t u = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16) | ((uint32_t)payload[2] << 8) | ((uint32_t)payload[3]);
            float v;
            memcpy(&v, &u, sizeof(v));
            if (outFloat) *outFloat = v;
            if (outInt) *outInt = (int32_t)roundf(v);
            return true;
        }
    } else if (pType == PAYLOAD_INT32) {
        if (looksAscii) {
            char tmp[UART_MAX_PAYLOAD + 1];
            size_t copyLen = (payloadLen < UART_MAX_PAYLOAD) ? payloadLen : UART_MAX_PAYLOAD;
            memcpy(tmp, payload, copyLen);
            tmp[copyLen] = '\0';
            long v = atol(tmp);
            if (outInt) *outInt = (int32_t)v;
            if (outFloat) *outFloat = (float)v;
            return true;
        } else if (payloadLen >= 4) {
            uint32_t u = ((uint32_t)payload[0] << 24) | ((uint32_t)payload[1] << 16) | ((uint32_t)payload[2] << 8) | ((uint32_t)payload[3]);
            int32_t iv = (int32_t)u;
            if (outInt) *outInt = iv;
            if (outFloat) *outFloat = (float)iv;
            return true;
        }
    }

    return false;
}

// Parse UART packet according to protocol
// Packet layout: [START][MSG_TYPE][PAYLOAD_TYPE][LENGTH][PAYLOAD...][CRC][END]
UART_MSG_TYPE parsePacket(const uint8_t *buffer, size_t bufferLen,
                         PAYLOAD_TYPE *pTypeOut,
                         uint8_t *payloadOut) {
    
    uint8_t length = buffer[3];     // Payload length
    // Verify valid packet
    // Minimum size (without terminator): STX(1) + TYPE(1) + PTYPE(1) + LEN(1) + CRC(1) = 5
    if (bufferLen < 5) return UART_MSG_NONE;
    if (buffer[0] != UART_START_BYTE) return UART_MSG_NONE;
    if (length > UART_MAX_PAYLOAD) return UART_MSG_NONE;
    // Check for explicit terminator after CRC. Accept both forms:
    //  - with terminator: total length == length + 6 and last byte == END
    //  - without terminator: total length == length + 5 (legacy/trimmed)
    if (bufferLen == (size_t)(length + 6) && buffer[bufferLen - 1] == UART_END_BYTE) {
        bool hasTerminator = true;
    } else if (bufferLen == (size_t)(length + 5)) {
        // no terminator present but length matches payload+CRC — accept if CRC checks
        bool hasTerminator = false;
    } else {
        return UART_MSG_NONE;
    }

    // Extract message type from valid packet
    UART_MSG_TYPE msgType = (UART_MSG_TYPE)buffer[1];
    // Set payload type from header
    PAYLOAD_TYPE pType = (PAYLOAD_TYPE)buffer[2];
    if (pTypeOut) {
        *pTypeOut = pType;
    }

    // Verify CRC
    uint8_t crcRx = buffer[4 + length];
    uint8_t crcCalc = computeCRC(msgType, pType, &buffer[4], length);
    if (crcRx != crcCalc) return UART_MSG_NONE;

    // If message does not carry a payload we care about, return early
    // NOTE: We now also copy payload for SHUTDOWN to propagate origin (SHUTDOWN_SRC)
    // and for STATUS to allow intermediaries (Control) to forward Stim status to Pi.
    // Extended stimulation parameters (frequency and burst length) are also parsed
    // as INT32 payloads.
    if ((msgType != UART_MSG_UPDATE_WIDTH) && (msgType != UART_MSG_UPDATE_AMP)
        && (msgType != UART_MSG_SEND_WIDTH) && (msgType != UART_MSG_SEND_AMP)
        && (msgType != UART_MSG_SHUTDOWN) && (msgType != UART_MSG_STATUS)
        && (msgType != UART_MSG_UPDATE_FREQ) && (msgType != UART_MSG_UPDATE_BURST)
        && (msgType != UART_MSG_SEND_FREQ) && (msgType != UART_MSG_SEND_BURST)) {
        // Payload type already set above; nothing further to copy
        return msgType;
    }

    // Add in null terminator to payload output
    uint8_t i;
    for (i = 0; i < length && i < UART_MAX_PAYLOAD; i++) {
        payloadOut[i] = buffer[4 + i];
    }
    if (i < UART_MAX_PAYLOAD) payloadOut[i] = '\0';

    return msgType;
}

// -----------------------------------------------------------------------------
// Streaming parser implementation
// -----------------------------------------------------------------------------

void streamParserInit(UartStreamParser *p) {
    if (!p) return;
    p->len = 0;
}

bool streamParserFeed(UartStreamParser *p,
                      const uint8_t *data, size_t dataLen,
                      size_t *consumed,
                      UART_MSG_TYPE *msgTypeOut,
                      PAYLOAD_TYPE *pTypeOut,
                      uint8_t *payloadOut,
                      size_t *payloadLenOut,
                      uint8_t *rawOut,
                      size_t *rawLenOut) {
    if (!p || !data) return false;
    // Append data into parser buffer (avoid overflow)
    size_t space = sizeof(p->buf) - p->len;
    size_t toCopy = (dataLen <= space) ? dataLen : space;
    if (toCopy > 0) memcpy(&p->buf[p->len], data, toCopy);
    p->len += toCopy;

    size_t scanPos = 0;
    while (p->len - scanPos >= 5) {
        // Find START
        if (p->buf[scanPos] != UART_START_BYTE) {
            scanPos++;
            continue;
        }

        // Need header present
        uint8_t payloadLen = p->buf[scanPos + 3];
        if (payloadLen > UART_MAX_PAYLOAD) { scanPos++; continue; }

        size_t totalWithEnd = (size_t)payloadLen + 6;
        size_t totalNoEnd = (size_t)payloadLen + 5;

        if (p->len - scanPos < totalNoEnd) break; // wait for more bytes

        // Try with END first if enough bytes
        if (p->len - scanPos >= totalWithEnd) {
            UART_MSG_TYPE mt = parsePacket(&p->buf[scanPos], totalWithEnd, pTypeOut, payloadOut);
            if (mt != UART_MSG_NONE) {
                // success
                if (msgTypeOut) *msgTypeOut = mt;
                if (payloadLenOut) *payloadLenOut = payloadLen;
                if (rawOut && rawLenOut) {
                    size_t rl = (totalWithEnd <= *rawLenOut) ? totalWithEnd : *rawLenOut;
                    memcpy(rawOut, &p->buf[scanPos], rl);
                    *rawLenOut = rl;
                }
                // consume
                scanPos += totalWithEnd;
                if (consumed) *consumed = scanPos;
                // compact remaining bytes
                if (scanPos < p->len) memmove(p->buf, &p->buf[scanPos], p->len - scanPos);
                p->len -= scanPos;
                return true;
            }
        }

        // Try no-end form
        if (p->len - scanPos >= totalNoEnd) {
            UART_MSG_TYPE mt = parsePacket(&p->buf[scanPos], totalNoEnd, pTypeOut, payloadOut);
            if (mt != UART_MSG_NONE) {
                if (msgTypeOut) *msgTypeOut = mt;
                if (payloadLenOut) *payloadLenOut = payloadLen;
                if (rawOut && rawLenOut) {
                    size_t rl = (totalNoEnd <= *rawLenOut) ? totalNoEnd : *rawLenOut;
                    memcpy(rawOut, &p->buf[scanPos], rl);
                    *rawLenOut = rl;
                }
                scanPos += totalNoEnd;
                if (consumed) *consumed = scanPos;
                if (scanPos < p->len) memmove(p->buf, &p->buf[scanPos], p->len - scanPos);
                p->len -= scanPos;
                return true;
            }
        }

        // malformed at this START, skip one byte and continue
        scanPos++;
    }

    // compact if we've skipped some bytes
    if (scanPos > 0) {
        if (scanPos < p->len) memmove(p->buf, &p->buf[scanPos], p->len - scanPos);
        p->len -= scanPos;
        if (consumed) *consumed = scanPos;
    } else {
        if (consumed) *consumed = 0;
    }

    return false;
}

// -----------------------------------------------------------------------------
// Convenience helper: read packet directly from a Stream (e.g., Serial1)
UART_MSG_TYPE readPacketFromStream(Stream &stream,
                                   UartStreamParser *parser,
                                   PAYLOAD_TYPE *pTypeOut,
                                   uint8_t *payloadOut,
                                   size_t *payloadLenOut,
                                   uint8_t *rawOut,
                                   size_t *rawLenOut) {
    if (!parser) return UART_MSG_NONE;

    // Read available bytes into a small temporary buffer to avoid blocking
    uint8_t tmp[64];
    size_t n = 0;
    while (stream.available() > 0 && n < sizeof(tmp)) {
        int b = stream.read();
        if (b < 0) break;
        tmp[n++] = (uint8_t)b;
    }

    size_t consumed = 0;
    UART_MSG_TYPE msgType = UART_MSG_NONE;

    if (n > 0) {
        bool got = streamParserFeed(parser, tmp, n, &consumed, &msgType, pTypeOut, payloadOut, payloadLenOut, rawOut, rawLenOut);
        if (got) return msgType;
    }

    // Even if no new bytes, check if parser already has a complete packet buffered
    bool got = streamParserFeed(parser, NULL, 0, &consumed, &msgType, pTypeOut, payloadOut, payloadLenOut, rawOut, rawLenOut);
    if (got) return msgType;

    return UART_MSG_NONE;
}

// -----------------------------------------------------------------------------
// Link maintenance helpers
// -----------------------------------------------------------------------------
void uartDrainInput(Stream &stream) {
    while (stream.available() > 0) {
        (void)stream.read();
    }
}

void uartResetParser(UartStreamParser *parser) {
    streamParserInit(parser);
}

void uartFlushLink(Stream &stream, UartStreamParser *parser) {
    uartDrainInput(stream);
    uartResetParser(parser);
}
