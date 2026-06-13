################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Inc/VL53L1X_api.c \
../Core/Inc/navigation.c \
../Core/Inc/sumo_logic.c \
../Core/Inc/vl53l1_platform.c 

OBJS += \
./Core/Inc/VL53L1X_api.o \
./Core/Inc/navigation.o \
./Core/Inc/sumo_logic.o \
./Core/Inc/vl53l1_platform.o 

C_DEPS += \
./Core/Inc/VL53L1X_api.d \
./Core/Inc/navigation.d \
./Core/Inc/sumo_logic.d \
./Core/Inc/vl53l1_platform.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Inc/%.o Core/Inc/%.su Core/Inc/%.cyclo: ../Core/Inc/%.c Core/Inc/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xC -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Inc

clean-Core-2f-Inc:
	-$(RM) ./Core/Inc/VL53L1X_api.cyclo ./Core/Inc/VL53L1X_api.d ./Core/Inc/VL53L1X_api.o ./Core/Inc/VL53L1X_api.su ./Core/Inc/navigation.cyclo ./Core/Inc/navigation.d ./Core/Inc/navigation.o ./Core/Inc/navigation.su ./Core/Inc/sumo_logic.cyclo ./Core/Inc/sumo_logic.d ./Core/Inc/sumo_logic.o ./Core/Inc/sumo_logic.su ./Core/Inc/vl53l1_platform.cyclo ./Core/Inc/vl53l1_platform.d ./Core/Inc/vl53l1_platform.o ./Core/Inc/vl53l1_platform.su

.PHONY: clean-Core-2f-Inc

