#include "app.hpp"
#include "ekf.hpp"
#include "imu.hpp"
#include "main.h"
#include <stdio.h>
#include<string.h>


extern "C" I2C_HandleTypeDef  hi2c1;
extern "C" UART_HandleTypeDef huart2;

void app_run(void)
{
icm20948 imu;
extended_kf ekf;
imudata data;
char msg[128];
if(!imu.init()) {
    snprintf(msg, sizeof(msg), "ERROR : ICM20948 not found on I2C1!\n");
    HAL_UART_Transmit(&huart2,(uint8_t*)mesg, strlen(msg),100);
    while (1){
        HAL_GPIO_TogglePin (GPIOA, GPIO_PIN_5);
        HAL_Delay(100);
    }
}

else{
    snprintf(msg,sizeof(msg),"ICM 20948 FOund...Staring EKF\n")
    HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg),100);
}

const float dt = 0.01f;

while (1){
    if(imu.readall(data)){


        ekf.predict(data.gyro,dt);

        ekf.update(data.accel,dt);

        EulerAngles angles = ekf.getAngles();


        int roll_x100  = static_cast<int>(angles.roll_deg  * 100.0f);
        int pitch_x100 = static_cast<int>(angles.pitch_deg * 100.0f);

        snprintf(msg, sizeof(msg), "Roll(x100): %d, Pitch(x100): %d\r\n",
                     roll_x100, pitch_x100);
        HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);
    }
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
    HAL_Delay(10);
}

}

