/*
  FabiWare - AsTeRICS Foundation
  For more info please visit: https://www.asterics-foundation.org

  Module: webserver.cpp - hosts the web GUI and exchanges AT commands with it

  This program is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; See the GNU General Public License:
  http://www.gnu.org/licenses/gpl-3.0.en.html

*/

#include "FabiWare.h"
#ifndef FLIPMOUSE

#include "webserver.h"
#include <WiFi.h>
#include <lwip/tcpbase.h>
#include <Hash.h>
#include <stdarg.h>
#include "webgui_files.h"     // created by scripts/pack_webgui.py

#define MAX_CONNECTIONS      6       // for requests. One more is used for the AT commands, the network library supports 10 (see platformio.ini)
#define START_PATH        "/start"   // small page which forwards to the web GUI
#define MAX_UNCONFIRMED   5840       // bytes per connection which were sent, but not confirmed yet (memory of the network library)
#define REQUEST_TIMEOUT   5000       // time for sending a request or receiving an answer (ms)
#define PAGE_TIMEOUT     20000       // time without any progress while sending the web GUI: lost packets can be repeated several times (ms)
#define KEEP_OPEN_TIME    5000       // time for the next request on the same connection (ms)
#define MIN_KEEP_OPEN_TIME 300       // the same if the connection is needed for others
#define MIN_UNUSED_TIME   1000       // the same if nothing was received at all: browsers also open connections in advance
#define MAX_HEADER_LINES   100
#define PING_INTERVAL     4000       // checks if the web GUI is still there (ms)
#define SOCKET_TIMEOUT   12000       // connection is lost if nothing was received for this time (ms)
#define WRITE_TIMEOUT     2000       // maximum time without any progress while sending a long answer (ms)
#define SEND_BUFFER_SIZE  1400       // one network packet
#define RECEIVE_BUFFER_SIZE 512
#define STREAM_ID_LENGTH    16
#define STOP_DELAY          100       // ms, for sending the last data before Wi-Fi is switched off

#define LOG_ENTRIES 40
#define LOG_LENGTH  80

static WiFiServer *server = NULL;
static char serverAddress[24];


//
//  Log of the last requests, for troubleshooting with different phones
//

static char logText[LOG_ENTRIES][LOG_LENGTH];
static uint32_t logCount = 0;

void webLog(const char *format, ...)
{
  char *line = logText[logCount++ % LOG_ENTRIES];
  int n = snprintf(line, LOG_LENGTH, "%lu ", (unsigned long)millis());
  va_list arguments;
  va_start(arguments, format);
  vsnprintf(line + n, LOG_LENGTH - n, format, arguments);
  va_end(arguments);
}

void printWebLog(Stream *S)
{
  for (uint32_t i = (logCount > LOG_ENTRIES) ? logCount - LOG_ENTRIES : 0; i < logCount; i++) S->println(logText[i % LOG_ENTRIES]);
}

/** @return true if all data were received by the other side.  window: size of the send buffer of the network library */
static bool allSent(WiFiClient &client, int window) { return client.availableForWrite() >= window; }

/** Number of bytes which can be sent now without waiting */
static int sendable(WiFiClient &client, int window)
{
  return MAX_UNCONFIRMED - (window - client.availableForWrite());
}


//
//  Connection for AT commands: WebSocket (RFC 6455).
//  Some systems open the web GUI in a restricted window (captive portal), where WebSockets might not be available. Alternative for this case:
//  GET /stream?<id> is answered by a text which never ends, POST /send?<id> transfers commands.
//

enum Opcode { OP_CONTINUE = 0, OP_TEXT = 1, OP_BINARY = 2, OP_CLOSE = 8, OP_PING = 9, OP_PONG = 10 };
#define CLOSE_REPLACED 4000                 // code for the web GUI: another one was connected, see wscomm.js
#define STREAM_REPLACED 0x04                // the same for a stream
#define FRAME_HEADER 4                      // our frames have max. 65535 bytes

static struct {
  WiFiClient client;
  bool open;
  bool stream;                              // GET /stream instead of a WebSocket: no frames
  char streamId[STREAM_ID_LENGTH + 1];      // chosen by the web GUI
  int window;
  uint32_t lastReceived, lastPing;

  uint8_t header[14];                       // of the frame which is currently received
  uint8_t headerLength;
  uint8_t opcode;
  uint32_t remaining;                       // bytes of the content which were not received yet
  uint8_t mask[4], maskIndex;

  uint8_t received[RECEIVE_BUFFER_SIZE];    // ring buffer
  uint16_t receivedStart, receivedCount;

  uint8_t send[FRAME_HEADER + SEND_BUFFER_SIZE];
  uint16_t sendCount;
} webSocket;

/** @param reason  for the log
    @param code    is sent to the web GUI, 0: none */
static void closeSocket(const char *reason, uint16_t code = 0)
{
  if (!webSocket.open) return;
  webSocket.open = false;
  webLog("web GUI disconnected: %s", reason);
  if (code) {
    uint8_t frame[4] = {0x80 | OP_CLOSE, 2, (uint8_t)(code >> 8), (uint8_t)code}, character = STREAM_REPLACED;
    if (sendable(webSocket.client, webSocket.window) < (int)sizeof(frame)) ;
    else if (webSocket.stream) webSocket.client.write(&character, 1);
    else webSocket.client.write(frame, sizeof(frame));
  }
  webSocket.client.stop(1);
  webSocket.client = WiFiClient();
  webSocket.receivedCount = webSocket.sendCount = 0;
}

/** @param streamId  NULL for a WebSocket */
static void openSocket(WiFiClient &client, int window, const char *streamId)
{
  closeSocket("replaced by another one", CLOSE_REPLACED);
  webSocket.stream = streamId;
  snprintf(webSocket.streamId, sizeof(webSocket.streamId), "%s", streamId ? streamId : "");
  webLog("web GUI connected (%s)", streamId ? "stream" : "WebSocket");
  webSocket.client = client;
  webSocket.window = window;
  webSocket.lastReceived = webSocket.lastPing = millis();
  webSocket.headerLength = 0;
  webSocket.remaining = 0;
  webSocket.receivedStart = webSocket.receivedCount = webSocket.sendCount = 0;
  webSocket.open = true;
}

static void sendControlFrame(enum Opcode opcode)
{
  if (webSocket.stream) return;
  uint8_t frame[2] = {(uint8_t)(0x80 | opcode), 0};
  if (sendable(webSocket.client, webSocket.window) >= (int)sizeof(frame)) webSocket.client.write(frame, sizeof(frame));
}

/** Sends the buffer as binary frame. (Text frames must not end within a character, which can't be guaranteed here)
    @return true if the buffer is empty */
static bool sendBuffer()
{
  if (!webSocket.sendCount) return true;
  uint16_t length = webSocket.sendCount;
  uint8_t start = (length < 126) ? 2 : 0;   // short frames have a shorter header
  if (sendable(webSocket.client, webSocket.window) < FRAME_HEADER + length) return false;
  if (webSocket.stream) {
    webSocket.sendCount = 0;
    webSocket.client.write(webSocket.send + FRAME_HEADER, length);
    return true;
  }
  webSocket.send[start] = 0x80 | OP_BINARY;
  if (start) webSocket.send[start + 1] = length;
  else {
    webSocket.send[1] = 126;
    webSocket.send[2] = length >> 8;
    webSocket.send[3] = length & 0xff;
  }
  webSocket.sendCount = 0;
  webSocket.client.write(webSocket.send + start, FRAME_HEADER - start + length);
  return true;
}

/** Processes the header of a frame. @return false if it is not complete yet */
static bool parseFrameHeader(uint8_t newByte)
{
  uint8_t *h = webSocket.header;
  h[webSocket.headerLength++] = newByte;
  if (webSocket.headerLength < 2) return false;
  uint8_t lengthBytes = ((h[1] & 0x7f) == 126) ? 2 : (((h[1] & 0x7f) == 127) ? 8 : 0);
  bool masked = h[1] & 0x80;
  if (webSocket.headerLength < 2 + lengthBytes + (masked ? 4 : 0)) return false;

  webSocket.headerLength = 0;
  webSocket.opcode = h[0] & 0x0f;
  webSocket.remaining = lengthBytes ? 0 : (h[1] & 0x7f);
  bool tooLong = false;
  for (uint8_t i = 0; i < lengthBytes; i++) {
    if (webSocket.remaining >> 24) tooLong = true;
    webSocket.remaining = (webSocket.remaining << 8) | h[2 + i];
  }
  webSocket.maskIndex = 0;
  if (masked) memcpy(webSocket.mask, h + 2 + lengthBytes, 4);

  // browsers always use a mask
  if (webSocket.opcode == OP_CLOSE) closeSocket("closed by the browser");
  else if (!masked || tooLong) closeSocket("invalid data");
  else if (webSocket.opcode == OP_PING) sendControlFrame(OP_PONG);
  return true;
}

static void storeReceived(uint8_t value)
{
  webSocket.received[(webSocket.receivedStart + webSocket.receivedCount++) % RECEIVE_BUFFER_SIZE] = value;
}

/** Reads from the network as long as there is space in the buffer */
static void receiveSocketData()
{
  if (webSocket.stream) return;                       // see readBody()
  uint8_t data[64];
  while (webSocket.open && (webSocket.receivedCount + sizeof(data) <= RECEIVE_BUFFER_SIZE) && webSocket.client.available()) {
    int length = webSocket.client.read(data, sizeof(data));
    if (length <= 0) return;
    webSocket.lastReceived = millis();
    for (int i = 0; (i < length) && webSocket.open; i++) {
      if (!webSocket.remaining) {
        parseFrameHeader(data[i]);
        continue;
      }
      webSocket.remaining--;
      uint8_t value = data[i] ^ webSocket.mask[webSocket.maskIndex++ & 3];
      if (webSocket.opcode > OP_BINARY) continue;     // content of ping and pong
      storeReceived(value);
    }
  }
}

static void updateSocket()
{
  if (!webSocket.open) return;
  receiveSocketData();
  if (!webSocket.open) return;
  uint32_t now = millis();          // must not be older than lastReceived
  if (!webSocket.client.connected() && !webSocket.receivedCount) {
    closeSocket((webSocket.client.status() == CLOSED) ? "connection aborted" : "connection ended by the other side");
    return;
  }
  if (now - webSocket.lastReceived >= SOCKET_TIMEOUT) {
    closeSocket("no answer");
    return;
  }
  sendBuffer();
  if (now - webSocket.lastPing >= PING_INTERVAL) {
    webSocket.lastPing = now;
    sendControlFrame(OP_PING);
  }
}

bool webConnected() { return webSocket.open; }

bool webReadyForReport() { return webSocket.open && !webSocket.sendCount; }

int webAvailable()
{
  if (!webSocket.receivedCount) receiveSocketData();
  return webSocket.receivedCount;
}

int webPeek() { return webAvailable() ? webSocket.received[webSocket.receivedStart] : -1; }

int webRead()
{
  int value = webPeek();
  if (value >= 0) {
    webSocket.receivedStart = (webSocket.receivedStart + 1) % RECEIVE_BUFFER_SIZE;
    webSocket.receivedCount--;
  }
  return value;
}

void webWrite(const uint8_t *data, size_t length)
{
  while (length && webSocket.open) {
    uint16_t part = min(length, (size_t)(SEND_BUFFER_SIZE - webSocket.sendCount));
    memcpy(webSocket.send + FRAME_HEADER + webSocket.sendCount, data, part);
    webSocket.sendCount += part;
    data += part;
    length -= part;
    if (webSocket.sendCount < SEND_BUFFER_SIZE) break;

    uint32_t start = millis();
    while (!sendBuffer()) {
      if (!webSocket.client.connected() || (millis() - start >= WRITE_TIMEOUT)) {
        closeSocket("data can't be sent");
        break;
      }
      delay(1);
    }
  }
}


//
//  HTTP connections: web GUI, and redirection to it (captive portal)
//

enum ConnectionState { CONNECTION_FREE, READ_REQUEST, READ_BODY, SEND_PAGE, FINISH };

static struct Connection {
  WiFiClient client;
  enum ConnectionState state;
  int window;
  uint32_t lastActivity;
  bool used;                      // at least one request was answered

  // request
  char line[128];                 // longer lines are cut off
  uint8_t lineLength;
  uint8_t lineCount;
  char path[96];                 // without parameters
  char parameters[STREAM_ID_LENGTH + 1];
  char host[64];
  bool get, post, keepOpen, upgrade, originValid, upToDate;
  char socketKey[32];
  uint32_t contentLength;

  // answer
  uint32_t position;
  uint32_t startTime;
} connections[MAX_CONNECTIONS];

static void startRequest(struct Connection *c)
{
  c->state = READ_REQUEST;
  c->lineLength = c->lineCount = 0;
  c->path[0] = c->socketKey[0] = c->parameters[0] = c->host[0] = 0;
  c->get = c->post = c->upgrade = c->upToDate = false;
  c->contentLength = 0;
  c->keepOpen = c->originValid = true;       // the origin is only sent if it matters
}

static bool hostValid(const struct Connection *c) { return !strcmp(c->host, serverAddress); }

static void freeConnection(struct Connection *c)
{
  c->client.stop(1);
  c->client = WiFiClient();
  c->state = CONNECTION_FREE;
}

/** @param headers  additional header lines, each of them ending with \r\n
    @param content  short text which is sent immediately */
static void sendHeader(struct Connection *c, const char *status, const char *headers, const char *content = "")
{
  char text[512];
  int n = snprintf(text, sizeof(text), "HTTP/1.1 %s\r\n%sContent-Length: %u\r\nConnection: %s\r\n\r\n%s",
                   status, headers, (unsigned)strlen(content), c->keepOpen ? "keep-alive" : "close", content);
  c->client.write((const uint8_t *)text, min(n, (int)sizeof(text) - 1));
  c->state = c->keepOpen ? READ_REQUEST : FINISH;
}

static void logRequest(const struct Connection *c, const char *result)
{
  webLog("%s %.24s%.28s: %s", c->get ? "GET" : (c->post ? "POST" : "?"), c->host, c->path, result);
}

static void sendError(struct Connection *c, const char *status)
{
  logRequest(c, status);
  c->keepOpen = false;
  sendHeader(c, status, "");
}

static void encodeBase64(const uint8_t *data, uint8_t length, char *text)
{
  static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  for (uint8_t i = 0; i < length; i += 3) {
    uint32_t bits = (data[i] << 16) | ((i + 1 < length) ? data[i + 1] << 8 : 0) | ((i + 2 < length) ? data[i + 2] : 0);
    *text++ = digits[bits >> 18];
    *text++ = digits[(bits >> 12) & 63];
    *text++ = (i + 1 < length) ? digits[(bits >> 6) & 63] : '=';
    *text++ = (i + 2 < length) ? digits[bits & 63] : '=';
  }
  *text = 0;
}

static void answerSocketRequest(struct Connection *c)
{
  if (!c->upgrade || !c->socketKey[0]) { sendError(c, "400 Bad Request"); return; }
  if (!c->originValid) { sendError(c, "403 Forbidden"); return; }

  char key[80], accept[32], text[160];
  uint8_t hash[20];
  snprintf(key, sizeof(key), "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", c->socketKey);
  sha1(key, strlen(key), hash);
  encodeBase64(hash, sizeof(hash), accept);
  snprintf(text, sizeof(text), "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", accept);
  c->client.setNoDelay(true);
  c->client.write((const uint8_t *)text, strlen(text));
  openSocket(c->client, c->window, NULL);
  c->client = WiFiClient();
  c->state = CONNECTION_FREE;
}

static void answerStreamRequest(struct Connection *c)
{
  static const char text[] = "HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n";
  if (!c->originValid || !c->parameters[0]) { sendError(c, "403 Forbidden"); return; }
  c->client.setNoDelay(true);
  c->client.write((const uint8_t *)text, strlen(text));
  openSocket(c->client, c->window, c->parameters);
  c->client = WiFiClient();
  c->state = CONNECTION_FREE;
}

/** Commands for the stream, also empty: tells that the web GUI is still there */
static void readBody(struct Connection *c, uint32_t now)
{
  if (!webSocket.open || !webSocket.stream || strcmp(webSocket.streamId, c->parameters)) { sendError(c, "410 Gone"); return; }
  webSocket.lastReceived = now;
  while (c->contentLength && (webSocket.receivedCount < RECEIVE_BUFFER_SIZE) && c->client.available()) {
    storeReceived(c->client.read());
    c->contentLength--;
    c->lastActivity = now;
  }
  if (c->contentLength) return;
  sendHeader(c, "204 No Content", "");
  if (c->state == READ_REQUEST) startRequest(c);
}

/** Phones and computers check after connecting to a network if there is internet access, by requesting a page with known content. If they get
    this answer instead, they open a window with the web GUI, like for signing in to the network of a hotel.
    Many programs in the background also request pages and follow the redirection. Therefore it leads to a very small page, only browsers go on
    from there to the web GUI. */
static void redirect(struct Connection *c)
{
  char headers[128], content[96];
  snprintf(headers, sizeof(headers), "Location: http://%s" START_PATH "\r\nCache-Control: no-store\r\nContent-Type: text/html\r\n", serverAddress);
  snprintf(content, sizeof(content), "<html><body><a href=\"http://%s/\">Start</a></body></html>", serverAddress);
  logRequest(c, "redirected");
  c->keepOpen = false;
  sendHeader(c, "302 Found", headers, content);
}

static void sendStartPage(struct Connection *c)
{
  logRequest(c, "forwarding");
  sendHeader(c, "200 OK", "Cache-Control: no-store\r\nContent-Type: text/html\r\n",
             "<!DOCTYPE html><html><head><meta http-equiv=\"refresh\" content=\"0;url=/\"></head><body><a href=\"/\">Start</a></body></html>");
}

static void answerRequest(struct Connection *c)
{
  c->used = true;
  if (server->hasClient()) c->keepOpen = false;       // the connection is needed for others
  if (!hostValid(c)) {
    if (c->post) sendError(c, "404 Not Found");       // data for another server, no browser window
    else redirect(c);
    return;
  }
  if (c->post && !strcmp(c->path, "/send") && c->originValid) { c->state = READ_BODY; return; }
  if (!c->get) { sendError(c, "405 Method Not Allowed"); return; }
  if (!strcmp(c->path, "/ws")) { answerSocketRequest(c); return; }
  if (!strcmp(c->path, "/stream")) { answerStreamRequest(c); return; }

  if (!strcmp(c->path, START_PATH)) { sendStartPage(c); return; }
  if (strcmp(c->path, "/")) {
    logRequest(c, "not found");
    sendHeader(c, "404 Not Found", "");
    return;
  }
  // the browser can keep the page, but has to ask if it is still valid: "no-cache"
  static const char headers[] = "ETag: \"" WEBGUI_VERSION "\"\r\nCache-Control: no-cache\r\n";
  logRequest(c, c->upToDate ? "known" : "sending");
  if (c->upToDate) { sendHeader(c, "304 Not Modified", headers); return; }
  char text[384];
  int n = snprintf(text, sizeof(text), "HTTP/1.1 200 OK\r\n%sContent-Type: text/html; charset=utf-8\r\nContent-Encoding: gzip\r\n"
                   "Content-Length: %u\r\nConnection: %s\r\n\r\n", headers, (unsigned)sizeof(webPage), c->keepOpen ? "keep-alive" : "close");
  c->client.write((const uint8_t *)text, n);
  c->position = 0;
  c->startTime = millis();
  c->state = SEND_PAGE;
}

/** @return the value if the line is the given header, otherwise NULL */
static const char *headerValue(const char *line, const char *name)
{
  size_t length = strlen(name);
  if (strncasecmp(line, name, length) || (line[length] != ':')) return NULL;
  line += length + 1;
  while (*line == ' ') line++;
  return line;
}

static void parseRequestLine(struct Connection *c)
{
  const char *value;
  if (c->lineCount++ == 0) {
    c->get = !strncmp(c->line, "GET ", 4);
    c->post = !strncmp(c->line, "POST ", 5);
    char *path = strchr(c->line, ' ');
    if (!path) return;
    path++;
    path[strcspn(path, " ")] = 0;
    char *parameters = strchr(path, '?');
    if (parameters) {
      *parameters++ = 0;
      snprintf(c->parameters, sizeof(c->parameters), "%.*s", STREAM_ID_LENGTH, parameters);
    }
    snprintf(c->path, sizeof(c->path), "%s", path);
  }
  else if ((value = headerValue(c->line, "Host"))) snprintf(c->host, sizeof(c->host), "%.63s", value);
  else if ((value = headerValue(c->line, "Origin"))) c->originValid = !strncmp(value, "http://", 7) && !strcmp(value + 7, serverAddress);
  else if ((value = headerValue(c->line, "Content-Length"))) c->contentLength = strtoul(value, NULL, 10);
  else if ((value = headerValue(c->line, "If-None-Match"))) c->upToDate = strstr(value, WEBGUI_VERSION);
  else if ((value = headerValue(c->line, "Upgrade"))) c->upgrade = !strcasecmp(value, "websocket");
  else if ((value = headerValue(c->line, "Connection"))) { if (!strcasecmp(value, "close")) c->keepOpen = false; }
  else if ((value = headerValue(c->line, "Sec-WebSocket-Key"))) snprintf(c->socketKey, sizeof(c->socketKey), "%.31s", value);
}

static void readRequest(struct Connection *c, uint32_t now)
{
  while ((c->state == READ_REQUEST) && c->client.available()) {
    int value = c->client.read();
    c->lastActivity = now;
    if (value == '\r') continue;
    if (value != '\n') {
      if (c->lineLength < sizeof(c->line) - 1) c->line[c->lineLength++] = value;
      continue;
    }
    c->line[c->lineLength] = 0;
    if (c->lineLength) {
      parseRequestLine(c);
      if (c->lineCount > MAX_HEADER_LINES) sendError(c, "431 Request Header Fields Too Large");
    }
    else if (c->lineCount) {          // the empty line is the end of the request
      answerRequest(c);
      if (c->state == READ_REQUEST) startRequest(c);
    }
    c->lineLength = 0;
  }
}

static void sendPage(struct Connection *c, uint32_t now)
{
  int length = min((int)(sizeof(webPage) - c->position), sendable(c->client, c->window));
  if (length <= 0) return;
  c->position += c->client.write(webPage + c->position, length);
  c->lastActivity = now;
  if (c->position < sizeof(webPage)) return;
  webLog("page sent in %lu ms", (unsigned long)(millis() - c->startTime));
  if (c->keepOpen) startRequest(c);
  else c->state = FINISH;
}

static void updateConnection(struct Connection *c, uint32_t now)
{
  if (c->state == CONNECTION_FREE) return;
  if (c->state == READ_REQUEST) readRequest(c, now);
  if (c->state == READ_BODY) readBody(c, now);
  if (c->state == SEND_PAGE) sendPage(c, now);
  if (c->state == CONNECTION_FREE) return;      // is used for AT commands now

  bool waiting = (c->state == READ_REQUEST) && c->used && !c->lineCount && !c->lineLength;
  uint32_t timeout = ((c->state == SEND_PAGE) || (c->state == FINISH)) ? PAGE_TIMEOUT : (waiting ? KEEP_OPEN_TIME : REQUEST_TIMEOUT);
  if ((c->state == SEND_PAGE) && (!c->client.connected() || (now - c->lastActivity >= timeout))) webLog("page aborted after %lu bytes", (unsigned long)c->position);
  if (!c->client.connected() || ((c->state == FINISH) && allSent(c->client, c->window)) ||
      (now - c->lastActivity >= timeout)) freeConnection(c);
}

/** @return connection for a new client: a free one, or the one which has been waiting for another request for the longest time */
static struct Connection *findConnection(uint32_t now)
{
  struct Connection *oldest = NULL;
  for (struct Connection &c : connections) {
    if (c.state == CONNECTION_FREE) return &c;
    bool waiting = (c.state == READ_REQUEST) && !c.lineCount && !c.lineLength && !c.client.available() &&
                   (now - c.lastActivity >= (c.used ? MIN_KEEP_OPEN_TIME : MIN_UNUSED_TIME));
    if (waiting && (!oldest || (now - c.lastActivity > now - oldest->lastActivity))) oldest = &c;
  }
  if (oldest) freeConnection(oldest);
  return oldest;
}

void updateWebServer()
{
  if (!server) return;
  updateSocket();
  uint32_t now = millis();
  for (struct Connection &c : connections) updateConnection(&c, now);
  while (server->hasClient()) {
    struct Connection *c = findConnection(now);
    if (!c) break;
    c->client = server->accept();
    c->window = c->client.availableForWrite();
    c->lastActivity = now;
    c->used = false;
    startRequest(c);
  }
}

void startWebServer(uint16_t port, const char *address)
{
  if (server) return;
  snprintf(serverAddress, sizeof(serverAddress), "%s", address);
  server = new WiFiServer(port);
  server->begin();
}

void stopWebServer()
{
  if (!server) return;
  if (webSocket.open) {            // the web GUI should still receive the answer to the command which has switched off Wi-Fi
    uint32_t start = millis();
    while (!sendBuffer() && (millis() - start < STOP_DELAY)) delay(1);
    delay(STOP_DELAY);
  }
  closeSocket("Wi-Fi off");
  for (struct Connection &c : connections) if (c.state != CONNECTION_FREE) freeConnection(&c);
  while (server->hasClient()) server->accept().stop(1);
  server->end();
  delete server;
  server = NULL;
}

#endif
