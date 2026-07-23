################################################################################
# MRS Version: 1.9.1
# 自动生成的文件。不要编辑！
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
D:/MRS/project/summer/v3_修改引脚/v3/user/src/isr.c \
D:/MRS/project/summer/v3_修改引脚/v3/user/src/main.c 

OBJS += \
./user_c/isr.o \
./user_c/main.o 

C_DEPS += \
./user_c/isr.d \
./user_c/main.d 


# Each subdirectory must supply rules for building sources it contributes
user_c/isr.o: D:/MRS/project/summer/v3_修改引脚/v3/user/src/isr.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
user_c/main.o: D:/MRS/project/summer/v3_修改引脚/v3/user/src/main.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@

