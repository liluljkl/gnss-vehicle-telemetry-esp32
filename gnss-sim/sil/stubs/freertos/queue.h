#pragma once
// FreeRTOS queue API used by src/main.cpp, backed by a std::deque.

#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef uint32_t UBaseType_t;

#define pdTRUE 1
#define pdFALSE 0
#define pdPASS pdTRUE

struct QueueDefinition {
  size_t capacity;
  size_t itemSize;
  std::deque<std::vector<uint8_t>> items;
};
typedef QueueDefinition* QueueHandle_t;

inline QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t itemSize) {
  return new QueueDefinition{length, itemSize, {}};
}

inline BaseType_t xQueueSend(QueueHandle_t queue, const void* item, TickType_t) {
  if (queue->items.size() >= queue->capacity) return pdFALSE;
  const uint8_t* bytes = static_cast<const uint8_t*>(item);
  queue->items.emplace_back(bytes, bytes + queue->itemSize);
  return pdPASS;
}

inline BaseType_t xQueueReceive(QueueHandle_t queue, void* item, TickType_t) {
  if (queue->items.empty()) return pdFALSE;
  memcpy(item, queue->items.front().data(), queue->itemSize);
  queue->items.pop_front();
  return pdTRUE;
}
