#include "beep.h"

#define LOG_TAG "beep:"

static rt_thread_t beep_thread_id = RT_NULL; // used to store the ID of the buzzer thread
rt_sem_t beep_sem = RT_NULL;                 // handle to store the semaphore object

/**********************************************************************************
 * @brief     Control the buzzer to emit two "beep" sounds, each lasting 100 milliseconds
 *            with a 150 millisecond interval in between
 * @author    xx
 * @date      2024-10-08
 *********************************************************************************/
void beep_ctrl(void)
{
    for (int i = 0; i < BEEP_TIMES; i++)
    {
        BEEP_START;
        rt_thread_mdelay(BEEP_TIME);
        BEEP_STOP;
        rt_thread_mdelay(BEEP_TIME);
    }
}
/**********************************************************************************
 * @brief     Buzzer thread entry function
 * @author    xx
 * @date      2024-10-08
 * @param     arg
 *********************************************************************************/
static void beep_thread_entry(void *arg)
{
    while (1)
    {
        rt_sem_take(beep_sem, RT_WAITING_FOREVER); // 等待信号量
        beep_ctrl();                               // 处理蜂鸣器事件
    }
}
/**********************************************************************************
 * @brief     buzzer thread initialization function
 * @author    xx
 * @date      2024-10-08
 * @return    int
 *********************************************************************************/
static int beep_thread_init(void)
{
    beep_sem = rt_sem_create("beep_sem", 0, RT_IPC_FLAG_FIFO);
    if (beep_sem == RT_NULL)
    {
        debug_printf(LOG_TAG, "beep semaphore create failed\n");
        return -1;
    }
    beep_thread_id = rt_thread_create(BEEP_THREAD_NAME,
                                      beep_thread_entry,
                                      RT_NULL,
                                      BEEP_STACK_SIZE,
                                      BEEP_PRIORITY,
                                      BEEP_TIMESLICE);
    if (beep_thread_id != NULL)
    {
        rt_thread_startup(beep_thread_id);
    }
    else
    {
        return -1;
    }
    return 0;
}
INIT_APP_EXPORT(beep_thread_init);

static int beep_sample(int argc, char **argv)
{
    rt_sem_release(beep_sem); 
    return 0;
}
MSH_CMD_EXPORT(beep_sample, "Control the buzzer\n");
