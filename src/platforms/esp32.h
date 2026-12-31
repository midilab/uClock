#include <Arduino.h>
#include <esp_arduino_version.h>

// the timer API in this file (timerBegin in Hz, timerRead/timerWrite) is the one
// of arduino-esp32 3.x
#if ESP_ARDUINO_VERSION_MAJOR < 3
    #error "uClock needs the arduino-esp32 core 3.x or newer. Please update your ESP32 boards package."
#endif

#include <freertos/task.h>
#include <freertos/semphr.h>

// esp32-specific timer
hw_timer_t * _uclockTimer = NULL;

// FreeRTOS main clock task size in bytes
#define CLOCK_STACK_SIZE    5*1024 // adjust for your needs, a sequencer with heavy serial handling should be large in size
TaskHandle_t taskHandle;
// run a tick now, in clockTask: callbacks stay out of the caller's lock
#define UCLOCK_HAS_PLATFORM_TICK_NOW
static inline void uclockPlatformTickNow() { if (taskHandle) xTaskNotifyGive(taskHandle); }
// mutex to protect the shared resource
SemaphoreHandle_t _mutex;
// mutex control for task
#define ATOMIC(X) { xSemaphoreTake(_mutex, portMAX_DELAY); X; xSemaphoreGive(_mutex); }

// forward declaration of uClockHandler
void uClockHandler();

// ISR handler
void ARDUINO_ISR_ATTR handlerISR(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    // Send a notification to task1
    vTaskNotifyGiveFromISR(taskHandle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// task for user clock process
void clockTask(void *pvParameters)
{
    while (1) {
        // wait for a notification from ISR
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uClockHandler();
    }
}

void initTimer(uint32_t init_clock)
{
    // initialize the mutex for shared resource access, kept if the
    // constructor already made it for the setters called before init()
    if (_mutex == nullptr)
        _mutex = xSemaphoreCreateMutex();

    // create the clockTask
    xTaskCreate(clockTask, "clockTask", CLOCK_STACK_SIZE, NULL, 1, &taskHandle);

    // arduino-esp32 3.x timerBegin() takes a frequency in Hz and its alarm is
    // counted in ticks at that frequency. 1 MHz makes the alarm value
    // microseconds, which is what init_clock/setTimer() receive.
    _uclockTimer = timerBegin(1000000);

    // attach to generic uclock ISR
    timerAttachInterrupt(_uclockTimer, &handlerISR);

    // init clock tick time
    timerAlarm(_uclockTimer, init_clock, true, 0); 
}

void setTimer(uint32_t us_interval)
{
    // set before init(), that starts the timer at the current tempo
    if (_uclockTimer == NULL)
        return;
    timerAlarm(_uclockTimer, us_interval, true, 0);
    // the hardware fires the alarm at once if the counter is already past it. In case it
    // doesn't, restart the counter and play the tick that is due
    if (timerRead(_uclockTimer) >= us_interval) {
        timerWrite(_uclockTimer, 0);
        uclockPlatformTickNow();
    }
}
