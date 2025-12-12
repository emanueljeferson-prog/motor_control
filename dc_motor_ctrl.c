#include <stdio.h>
#include "pico/stdlib.h"
#include "motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "math.h"

#define SAMPLE_TIME_MS 10

double REF[16] = { -16.0, -14.2, -12.4, -10.7, -8.9, -7.1, -5.3, -3.6, 3.6, 5.3, 7.1, 8.9, 10.7, 12.4, 14.2, 16.0 };

double ref;
uint64_t k = 0;
SemaphoreHandle_t speedReady;

void setpointGenerator(uint64_t k)
{
    float second = k * (float)SAMPLE_TIME_MS / 1000.0; 
    int index = ((int)(second / 8)) % 16; 
    ref = REF[index];
}

void motorControl(void* parameters)
{
    motor_t* motor = (motor_t*)parameters;
    for(;;)
    {
        if (xSemaphoreTake(speedReady, portMAX_DELAY) == pdTRUE)
        {
            setpointGenerator(k++);
            mrac_step_filtered(&(motor->controller),  ref, motor->encoder->filtered);
            speedControl(motor, ref);
        }
    }
}

void readSpeed(void* parameters)
{
    motor_t* motor = (motor_t*)parameters;
    TickType_t lastWakeTime = xTaskGetTickCount();
    for(;;)
    {
        getSpeedMotor(motor);
        filterSpeedEncoder(motor->encoder);
        //movingAverageFilter(motor->encoder);
        //printf("%f\t%f\n", motor->encoder->filtered,motor->encoder->speed);
        printf("%.1f\t%f\t%f\n", motor->encoder->filtered,motor->controller.mrac.ym, ref);
        //printf("ref: %f - w: %f - wm %f - pwm: %d - Kp: %f - Ki: %f\n", ref, motor->encoder->filtered,motor->controller.mrac.ym, motor->encoder->filtered,motor->controller.u, motor->encoder->filtered,motor->controller.Kp, motor->encoder->filtered,motor->controller.Ki);
        //printf("ref: %.2f - w: %.2f - wm: %.2f - pwm: %d - Kp: %.4f - Ki: %.4f\n",
        //    ref,
        //    motor->encoder->filtered,
        //    motor->controller.mrac.ym,
        //    motor->controller.u,
        //    motor->controller.Kp,
        //    motor->controller.Ki
        //);
        //printf("%f\t%f\n",
        //    motor->controller.Kp,
        //    motor->controller.Ki
        //);
        //printf("%d\t\n",
        //    motor->controller.u
        //);
        xSemaphoreGive(speedReady);
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(SAMPLE_TIME_MS));
    }
}

int main()
{
    stdio_init_all();
    motor_t motor1; 
    motor1.id = (uint8_t)(1); 
    encoders[0].pinA = 18;
    encoders[0].pinB = 19; 
    motor1.encoder = &encoders[0]; 
    motor1.driver.channelA.pin = 21;
    motor1.driver.channelB.pin = 20;
    motor1.controller.Kp = 131.6f;
    motor1.controller.Ki = 10.01f;
    motor1.controller.Kd = 0.0f;
    motor1.controller.dt = 0.01;

    motor1.controller.mrac.wn = 17.54f;
    motor1.controller.mrac.xi = 0.456f;
    motor1.controller.mrac.gamma_p = 0.00010f;
    motor1.controller.mrac.gamma_i = 0.00010f;
    motor1.controller.mrac.lambda = 0.00f;
    initMotor(&motor1);
    TaskHandle_t spdTaskHandle = NULL; 
    TaskHandle_t ctrlTaskHandle = NULL; 

    speedReady = xSemaphoreCreateBinary();

    uint32_t status1 = xTaskCreate(readSpeed, "speed_measure", 1024, (void*)(&motor1), 2, &spdTaskHandle);
    uint32_t status2 = xTaskCreate(motorControl, "motor_control", 1024, (void*)(&motor1), 1, &ctrlTaskHandle);
    vTaskStartScheduler(); 
    while (true) {}
}
