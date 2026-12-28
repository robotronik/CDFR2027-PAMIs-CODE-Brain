#include "mastLink/mastLink.hpp"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "mastLink/protocol.hpp"
#include "wifi/wifi.hpp"

static const char* TAG = "mastLink";

static constexpr int PERIOD_MS = 100;
static constexpr int PRIORITY = 4; // below controlLink (5), above the OTA (1)
// About 2 KB of messages in the task's frames, plus getaddrinfo and logging
static constexpr int STACK_BYTES = 6144;
static constexpr int CORE = 0;
static constexpr int RETRY_MS = 1000;
// The station stays awake this long after it sends: a later answer is delayed by the Wi-Fi power saving
static constexpr int RECEIVE_TIMEOUT_MS = 50;

static int pamiId = 0;

// -1 if the mast's name isn't found or the socket fails
static int connectToMast() {
    addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* found = nullptr;
    if (getaddrinfo(CONFIG_MAST_HOST, nullptr, &hints, &found) != 0) {
        ESP_LOGW(TAG, "%s not found", CONFIG_MAST_HOST);
        return -1;
    }
    sockaddr_in address = *(sockaddr_in*)found->ai_addr;
    address.sin_port = htons(MAST_PORT);
    freeaddrinfo(found);

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        ESP_LOGE(TAG, "cannot open a socket");
        return -1;
    }
    timeval timeout = {};
    timeout.tv_usec = RECEIVE_TIMEOUT_MS * 1000;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    // From then on, the socket only receives what comes from the mast
    if (connect(sock, (sockaddr*)&address, sizeof(address)) != 0) {
        ESP_LOGE(TAG, "cannot connect the socket");
        close(sock);
        return -1;
    }
    return sock;
}

// Sends the report and handles the answer. False without a valid one.
static bool exchange(int sock, Pami& pami, const Pose& pose) {
    // One byte more than the longest message, so that a longer datagram isn't cut to a valid size
    uint8_t bytes[sizeof(TableMessage) + 1];
    // Drop the late answers to the reports before this one
    while (recv(sock, bytes, sizeof(bytes), MSG_DONTWAIT) >= 0) {
    }
    ReportMessage report = {MAST_PROTOCOL_VERSION, MessageType::Report, (uint8_t)pamiId, pami.hasStarted, pose};
    send(sock, &report, sizeof(report), 0); // fails while the Wi-Fi is down: the next cycle tries again
    int size = recv(sock, bytes, sizeof(bytes), 0);
    if (size < 0) {
        return false;
    }

    StartMessage start;
    if (decodeStart(bytes, size, &start)) {
        pami.team.set(start.team);
        pami.startTime.set(std::chrono::steady_clock::now() - std::chrono::milliseconds(start.elapsedMs));
        return true;
    }
    TableMessage table;
    if (decodeTable(bytes, size, &table)) {
        publishTable(table, pami.table);
        return true;
    }
    ESP_LOGW(TAG, "answer refused: %d bytes, version %d", size, bytes[0]);
    return false;
}

static void mastLinkTask(void* arg) {
    Pami& pami = *(Pami*)arg;
    int sock = -1;
    while (sock < 0) {
        vTaskDelay(pdMS_TO_TICKS(RETRY_MS));
        if (wifiHasIp()) {
            sock = connectToMast();
        }
    }

    ESP_LOGI(TAG, "%s found", CONFIG_MAST_HOST); // if nothing follows: it doesn't answer, or we have no pose to send
    bool wasAnswering = false;
    TickType_t lastWake = xTaskGetTickCount();
    while (true) {
        Pose pose;
        if (pami.pose.get(&pose, MAX_AGE)) {
            bool isAnswering = exchange(sock, pami, pose);
            if (isAnswering != wasAnswering) {
                ESP_LOGI(TAG, "mast %s", isAnswering ? "answering" : "silent");
                wasAnswering = isAnswering;
            }
        }
        xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

bool startMastLink(Pami& pami, int id) {
    // Without Wi-Fi the network stack isn't started, and wifiHasIp would crash
    if (strlen(CONFIG_WIFI_SSID) == 0) {
        ESP_LOGW(TAG, "Wi-Fi off: no mast, the match will not start");
        return true;
    }
    pamiId = id;
    if (xTaskCreatePinnedToCore(mastLinkTask, "mastLink", STACK_BYTES, &pami, PRIORITY, nullptr, CORE) != pdPASS) {
        ESP_LOGE(TAG, "cannot create task");
        return false;
    }
    return true;
}
