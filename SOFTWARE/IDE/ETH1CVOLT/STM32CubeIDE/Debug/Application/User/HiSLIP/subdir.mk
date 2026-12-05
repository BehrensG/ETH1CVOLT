################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Application/User/HiSLIP/hislip.c \
../Application/User/HiSLIP/hislip_async.c \
../Application/User/HiSLIP/hislip_sync.c 

OBJS += \
./Application/User/HiSLIP/hislip.o \
./Application/User/HiSLIP/hislip_async.o \
./Application/User/HiSLIP/hislip_sync.o 

C_DEPS += \
./Application/User/HiSLIP/hislip.d \
./Application/User/HiSLIP/hislip_async.d \
./Application/User/HiSLIP/hislip_sync.d 


# Each subdirectory must supply rules for building sources it contributes
Application/User/HiSLIP/%.o Application/User/HiSLIP/%.su Application/User/HiSLIP/%.cyclo: ../Application/User/HiSLIP/%.c Application/User/HiSLIP/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DMAX5719_BIPOLAR -DHAL_SPI_MODULE_ENABLED -DNX_ENABLE_EXTENDED_NOTIFY_SUPPORT -DUSE_FULL_LL_DRIVER -DUSE_PWR_LDO_SUPPLY -DTX_INCLUDE_USER_DEFINE_FILE -DFX_INCLUDE_USER_DEFINE_FILE -DNX_INCLUDE_USER_DEFINE_FILE -DUSE_HAL_DRIVER -DSTM32H743xx -c -I../../Core/Inc -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/VXI11" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/mDNS" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/BSP" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/BSD" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/SCPI" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/HiSLIP" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/libscpi/inc" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/libscpi/inc/scpi" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/libscpi/src" -I"/home/grzegorz/git/ETH1CVOLT/SOFTWARE/IDE/ETH1CVOLT/STM32CubeIDE/Application/User/libscpi" -I../../AZURE_RTOS/App -I../../FileX/App -I../../NetXDuo/App -I../../NetXDuo/Target -I../../Drivers/STM32H7xx_HAL_Driver/Inc -I../../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../../Drivers/CMSIS/Include -I../../Middlewares/ST/filex/common/inc/ -I../../Middlewares/ST/filex/ports/generic/inc/ -I../../Drivers/BSP/Components/lan8742/ -I../../Middlewares/ST/netxduo/common/drivers/ethernet/ -I../../Middlewares/ST/netxduo/addons/dhcp/ -I../../Middlewares/ST/netxduo/common/inc/ -I../../Middlewares/ST/netxduo/ports/cortex_m7/gnu/inc/ -I../../Middlewares/ST/netxduo/addons/mdns/ -I../../Middlewares/ST/netxduo/addons/web/ -I../../Middlewares/ST/threadx/common/inc/ -I../../Middlewares/ST/threadx/ports/cortex_m7/gnu/inc/ -I../../Middlewares/ST/threadx/utility/low_power/ -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-User-2f-HiSLIP

clean-Application-2f-User-2f-HiSLIP:
	-$(RM) ./Application/User/HiSLIP/hislip.cyclo ./Application/User/HiSLIP/hislip.d ./Application/User/HiSLIP/hislip.o ./Application/User/HiSLIP/hislip.su ./Application/User/HiSLIP/hislip_async.cyclo ./Application/User/HiSLIP/hislip_async.d ./Application/User/HiSLIP/hislip_async.o ./Application/User/HiSLIP/hislip_async.su ./Application/User/HiSLIP/hislip_sync.cyclo ./Application/User/HiSLIP/hislip_sync.d ./Application/User/HiSLIP/hislip_sync.o ./Application/User/HiSLIP/hislip_sync.su

.PHONY: clean-Application-2f-User-2f-HiSLIP

