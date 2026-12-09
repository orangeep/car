/*********************************************************************************************************************
* CYT4BB Opensource Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 CYT4BB 开源库的一部分
*
* CYT4BB 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main_cm7_1
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          IAR 9.40.1
* 适用平台          CYT4BB
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2024-1-4       pudding            first version
********************************************************************************************************************/
#include "zf_common_headfile.h"
// 打开新的工程或者工程移动了位置务必执行以下操作
// 第一步 关闭上面所有打开的文件
// 第二步 project->clean  等待下方进度条走完

#include "DISPLAY/shared_frame.h"
#include "DISPLAY/display.h"
#include "DISPLAY/vision_stream.h"

// **************************** 代码区域 ****************************

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);     // 时钟配置及系统初始化<务必保留>
    debug_info_init();                 // 调试串口信息初始化

    display_init();                    // IPS200 归这个核管，CM7_0 那边已经不再碰屏幕
    vision_stream_init();              // 只建 CRC 表和打开 DWT 计数器，不碰 WiFi

    static DisplayFrame frame;

    bool linked = false;               // 图传有没有连上电脑
    uint32_t retry_tick = DWT->CYCCNT;

    while(true)
    {
        // 显示永远跑，WiFi 连不上也不能把屏幕拖黑
        if(display_fetch(&frame))
        {
            display_render(&frame);
            if(linked && !vision_stream_send(&frame))
            {
                // 短传会让这条 TCP 流的字节流错位，只能重连
                vision_stream_disconnect();
                linked = false;
            }
        }
        else
        {
            system_delay_us(200);
        }

        if(linked)
        {
            vision_stream_poll();
            if(vision_stream_link_dead())
            {
                vision_stream_disconnect();
                linked = false;
            }
        }
        else if(DWT->CYCCNT - retry_tick >= SystemCoreClock)
        {
            retry_tick = DWT->CYCCNT;
            linked = vision_stream_connect();
        }
    }
}

// **************************** 代码区域 ****************************
