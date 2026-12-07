#pragma once

#include <Arduino.h>

// ************************************** RP2040 & RP235x ******************************************
#if defined(ARDUINO_ARCH_RP2040)  // Arduino-Pico defines ARDUINO_ARCH_RP2040 for the RP235x as well

/// @brief The bytes of heap in use.
inline uint32_t getUsedHeap()
{
	return static_cast<uint32_t>(rp2040.getUsedHeap());
}

/// @brief The calling task's free stack, in bytes: with FreeRTOS, the least it has had
/// @brief since it started; without, the free stack now.
inline uint32_t getFreeStack()
{
#if defined(INC_FREERTOS_H)
	// FreeRTOS gives the high-water mark in stack words, not bytes.
	return static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr)) * sizeof(StackType_t);
#else
	return static_cast<uint32_t>(rp2040.getFreeStack());
#endif
}
// ******************************************* STM32 ***********************************************
#elif defined(ARDUINO_ARCH_STM32)
#include <malloc.h>

extern "C" char* sbrk(int increment);

/// @brief The bytes of heap in use.
inline uint32_t getUsedHeap()
{
	// STM32duino has no function of its own; STM32FreeRTOS uses newlib's malloc by default.
	return static_cast<uint32_t>(mallinfo().uordblks);
}

/// @brief The calling task's free stack, in bytes: with FreeRTOS, the least it has had
/// @brief since it started; without, the free stack now.
inline uint32_t getFreeStack()
{
#if defined(INC_FREERTOS_H)
	// FreeRTOS gives the high-water mark in stack words, not bytes.
	return static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr)) * sizeof(StackType_t);
#else
	// As on the ATtiny: the gap between the stack, growing down, and the heap's end.
	char stackTop;
	return static_cast<uint32_t>(&stackTop - sbrk(0));
#endif
}
// ******************************************* ESP32 ***********************************************
#elif defined(ARDUINO_ARCH_ESP32)

/// @brief The bytes of heap in use.
inline uint32_t getUsedHeap()
{
	return ESP.getHeapSize() - ESP.getFreeHeap();
}

/// @brief The calling task's free stack, in bytes: the least it has had since it started.
inline uint32_t getFreeStack()
{
	// The ESP32 always runs FreeRTOS, and ESP-IDF's gives the high-water mark in bytes.
	return static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
}

#else
#error "getUsedHeap() and getFreeStack() don't support this platform"
#endif