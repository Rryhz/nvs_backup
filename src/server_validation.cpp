#include "server_validation.h"
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_system.h>

// STATIC SERVER IP - WiFi network range
const char *SERVER_IP_CSTR = "192.168.6.10";
const int SERVER_PORT = 3000;
const char *SERVER_PATH = "/api/v1/validation";
// Public test endpoint (HTTP)
const char *API_PUBLIC = "http://postman-echo.com/badpath";

// ===== Persistent entry queue in NVS (ring buffer) =====
Preferences qNvs;
static const char *NVS_NS_QUEUE = "entryq";
static const char *KEY_HEAD_NVS = "head";
static const char *KEY_TAIL_NVS = "tail";
static const int Q_MAX_NVS = 64; // adjust as needed

static bool isTransientHTTP(int code)
{
    if (code < 0)
        return true; // e.g., -1 timeout, -11 read timeout
    if (code == 429)
        return true; // rate limited
    if (code >= 500 && code < 600)
        return true; // server errors
    return false;    // 4xx (except 429) = permanent
}

void initEntryQueueNVS()
{
    qNvs.begin(NVS_NS_QUEUE, false);
    if (!qNvs.isKey(KEY_HEAD_NVS))
        qNvs.putUInt(KEY_HEAD_NVS, 0);
    if (!qNvs.isKey(KEY_TAIL_NVS))
        qNvs.putUInt(KEY_TAIL_NVS, 0);
}

uint32_t getNvsQueueSize()
{
    uint32_t h = qNvs.getUInt(KEY_HEAD_NVS, 0);
    uint32_t t = qNvs.getUInt(KEY_TAIL_NVS, 0);
    return (t - h);
}

bool enqueueJsonNVS(const String &json)
{
    uint32_t h = qNvs.getUInt(KEY_HEAD_NVS, 0);
    uint32_t t = qNvs.getUInt(KEY_TAIL_NVS, 0);
    if ((t - h) >= Q_MAX_NVS)
    {
        Serial.println("⚠️ NVS queue full");
        return false;
    }
    char key[16];
    snprintf(key, sizeof(key), "e_%u", t % Q_MAX_NVS);
    qNvs.putString(key, json);
    qNvs.putUInt(KEY_TAIL_NVS, t + 1);
    Serial.printf("🗂️ Enqueued (NVS). size=%u\n", (t - h) + 1);
    return true;
}

bool peekJsonNVS(String &out)
{
    uint32_t h = qNvs.getUInt(KEY_HEAD_NVS, 0);
    uint32_t t = qNvs.getUInt(KEY_TAIL_NVS, 0);
    if (h == t)
        return false; // empty
    char key[16];
    snprintf(key, sizeof(key), "e_%u", h % Q_MAX_NVS);
    out = qNvs.getString(key, "");
    return out.length() > 0;
}

void popJsonNVS()
{
    uint32_t h = qNvs.getUInt(KEY_HEAD_NVS, 0);
    uint32_t t = qNvs.getUInt(KEY_TAIL_NVS, 0);
    if (h == t)
        return;
    char key[16];
    snprintf(key, sizeof(key), "e_%u", h % Q_MAX_NVS);
    qNvs.remove(key);
    qNvs.putUInt(KEY_HEAD_NVS, h + 1);
    Serial.printf("✅ Dequeued (NVS). size=%u\n", (t - (h + 1)));
}

// ===== NVS retry worker (simple fixed interval) =====
static unsigned long lastRetryMsNVS = 0;
static unsigned long retryEveryMsNVS = 5000; // try every 5s

void processEntryQueueNVS()
{
    if (millis() - lastRetryMsNVS < retryEveryMsNVS)
        return;
    lastRetryMsNVS = millis();

    if (getNvsQueueSize() == 0)
        return;

    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("⏳ Retry (NVS) skipped: WiFi down");
        return;
    }

    String json;
    if (!peekJsonNVS(json))
        return;

    WiFiClient client; // For HTTPS: use WiFiClientSecure (+ setInsecure()/CA)
    client.setNoDelay(true);
    client.setTimeout(3000);

    HTTPClient http;
    http.setTimeout(5000);

    // TEST endpoint:
    if (!http.begin(client, "192.168.6.100", 3000, "/ok"))
    {
        Serial.println("❌ begin() failed (NVS retry). Will try later");
        return; // keep item
    }
    // PROD (nanti):
    // if (!http.begin(client, SERVER_IP_CSTR, SERVER_PORT, SERVER_PATH_ENTRY)) { ... }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("Connection", "close");
    http.addHeader("Accept", "application/json");

    int code = http.POST((uint8_t *)json.c_str(), json.length());
    Serial.printf("🔁 retry (NVS) -> HTTP %d\n", code);

    if (code >= 200 && code < 300)
    {
        popJsonNVS(); // success
    }
    else if (code >= 400 && code < 500 && code != 429)
    {
        Serial.printf("🧯 permanent on retry (%d) -> drop item\n", code);
        popJsonNVS(); // drop permanent error so queue won't stall
    }
    else
    {
        Serial.println("↩️ transient -> keep in NVS queue, will retry later");
    }

    http.end();
}

bool notifyEntry(const String &csn, const char *direction /*= "in"*/)
{
    String csnUpper = csn;
    csnUpper.toUpperCase();

    // Build JSON once (so we could enqueue exact same payload on transient failure)
    JsonDocument doc;
    doc["cardData"] = "e|" + csnUpper + "|buildingId|deviceId|" + String(direction);
    doc["qrData"] = nullptr;
    doc["ts"] = (uint32_t)(millis() / 1000);
    String body;
    body.reserve(160);
    serializeJson(doc, body);

    // Policy: if Wi-Fi is down, CE should not run -> do NOT enqueue
    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("❌ WiFi not connected! (skip, no enqueue)");
        return false;
    }

    long rssi = WiFi.RSSI();
    Serial.printf("📶 WiFi RSSI: %ld dBm (better if > -65)\n", rssi);

    WiFiClient client;
    client.setNoDelay(true);
    client.setTimeout(3000);

    HTTPClient http;
    http.setTimeout(5000);

    // BEGIN: if this fails -> pre-flight issue -> do NOT enqueue
    // For TEST:
    if (!http.begin(client, "192.168.6.100", 3000, "/ok"))

    {
        Serial.println("❌ HTTP begin failed! (skip, no enqueue)");
        return false;
    }
    // For PROD (nanti):
    // if (!http.begin(client, SERVER_IP_CSTR, SERVER_PORT, SERVER_PATH_ENTRY)) { ... }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("Connection", "close");
    http.addHeader("Accept", "application/json");

    Serial.println("🌐 Connecting to server (notify)...");
    Serial.println("📤 Request: " + body);

    int code = http.POST((uint8_t *)body.c_str(), body.length());
    Serial.printf("📨 notifyEntry HTTP: %d\n", code);

    bool ok = false;
    if (code >= 200 && code < 300)
    {
        ok = true;
        Serial.println("✅ notifyEntry success");
    }
    else
    {
        if (isTransientHTTP(code))
        {
            Serial.println("⚠️ transient failure -> enqueue to NVS");
            enqueueJsonNVS(body);
        }
        else
        {
            Serial.printf("🧯 permanent failure (%d) -> NOT enqueued\n", code);
        }
    }

    http.end();
    return ok;
}

bool validateCSN(const String &csn)
{
    String csnUpper = csn;
    csnUpper.toUpperCase();

    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("❌ WiFi not connected!");
        return false;
    }

    // (Optional) check Wi-Fi signal quality
    long rssi = WiFi.RSSI();
    Serial.printf("📶 WiFi RSSI: %ld dBm (better if > -65)\n", rssi);

    WiFiClient client;
    client.setNoDelay(true);  // reduce Nagle latency
    client.setTimeout(10000); // socket read timeout

    HTTPClient http;
    http.setTimeout(5000); // HTTP timeout (headers/body)
    http.setReuse(false);  // try keep-alive to avoid repeated handshakes

    unsigned long t0 = millis();
    // Use host/port/path overload (avoid URL parsing & DNS)
    if (!http.begin(client, SERVER_IP_CSTR, SERVER_PORT, SERVER_PATH))
    {
        Serial.println("❌ HTTP begin failed!");
        return false;
    }
    unsigned long t1 = millis();

    http.addHeader("Content-Type", "application/json");
    http.addHeader("Connection", "close");
    http.addHeader("Accept", "application/json");
    // Minimal allocations: JsonDocument + pre-reserved String
    JsonDocument doc;
    String cardDataSample;
    cardDataSample.reserve(64);
    cardDataSample = "v|" + csnUpper + "|buildingId|deviceId|out";
    doc["cardData"] = cardDataSample;
    doc["qrData"] = nullptr;

    String requestBody;
    requestBody.reserve(128);
    serializeJson(doc, requestBody);

    Serial.println("🌐 Connecting to server: http://" + String(SERVER_IP_CSTR) + ":" + String(SERVER_PORT) + SERVER_PATH);
    Serial.println("📤 Request: " + requestBody);

    unsigned long t2 = millis();
    int responseCode = http.POST((uint8_t *)requestBody.c_str(), requestBody.length());
    unsigned long t3 = millis();

    Serial.printf("⏱️ begin(): %lums, POST(): %lums, total: %lums\n",
                  t1 - t0, t3 - t2, t3 - t0);
    Serial.printf("📨 Response code: %d\n", responseCode);

    bool isValid = false;
    if (responseCode >= 200 && responseCode < 300)
    {
        // If needed, read the response body:
        String body = http.getString();
        Serial.println("✅ Body: " + body);
        isValid = true;
    }
    else if (responseCode == 401)
    {
        Serial.println("🚫 Unauthorized: " + http.getString());
    }
    else if (responseCode == -1)
    {
        Serial.printf("❌ TIMEOUT - Check server IP: %s\n", SERVER_IP_CSTR);
    }
    else
    {
        Serial.println("❌ Request failed: " + String(responseCode));
    }

    http.end();
    return isValid;
}

String arrayToHexString(uint8_t *data, uint8_t length)
{
    String hexString = "";
    for (int i = 0; i < length; i++)
    {
        if (data[i] < 0x10)
        {
            hexString += "0";
        }
        hexString += String(data[i], HEX);
    }
    hexString.toUpperCase();
    return hexString;
}

String formatCSNForServer(uint8_t *csn, uint8_t length)
{
    return arrayToHexString(csn, length);
}

void clearNvsQueue()
{
    qNvs.begin(NVS_NS_QUEUE, false);
    qNvs.clear();
    qNvs.putUInt(KEY_HEAD_NVS, 0);
    qNvs.putUInt(KEY_TAIL_NVS, 0);
    Serial.println("🧹 NVS queue cleared");
}