#include "mj_3000.h"
#include "communication.h"

#define LOG_TAG "camera:"

// Level trigger, automatic sensing (automatic sensing sensitivity is medium)
static uint8_t level_open[] = {0x07, 0xc6, 0x04, 0x08, 0x00, 0x8a, 0x00, 0xfe, 0x9d};
// static uint8_t auto_open[] = {0x07,0xc6,0x04,0x08,0x00,0x8a,0x09,0xfe,0x94};
// static uint8_t sensitivity_medium[] = {0x08,0xc6,0x04,0x08,0x00,0xf2,0x04,0x02,0xfe,0x2e};

// Add a carriage return at the end of the camera return data
//  static uint8_t carriage_return[] = {0x08,0xc6,0x04,0x08,0x00,0xf2,0x05,0x02,0xfe,0x2d};
static uint8_t carriage_no_return[] = {0x08, 0xc6, 0x04, 0x08, 0x00, 0xf2, 0x05, 0x00, 0xfe, 0x2f};

// Camera power management (no sleep and hibernation)
static uint8_t power_no_sleep[] = {0x07, 0xc6, 0x04, 0x08, 0x00, 0x80, 0x00, 0xfe, 0xa7};
static uint8_t power_open_sleep[] = {0x07, 0xc6, 0x04, 0x08, 0x00, 0x80, 0x01, 0xfe, 0xa6};

static uint8_t wake_up = 0x00;
static uint8_t camera_ack[] = {0x04, 0xd0, 0x00, 0x00, 0xff, 0x2c};

static struct camera_ops tube_camera_ops = {
    .camera_handle = CAMERA_HANDLE,
    .camera_name = CAMERA_NAME,
    .target_pin.gpio_group = CAMERA_TARGET_GROUP,
    .target_pin.gpio_pin = CAMERA_TARGET_PIN,
    .read_delay = CAMERA_TIME,
    .camera_mutex = RT_NULL,
    .camera_uart_buffer.uart_flg = 0,
    .camera_uart_buffer.uart_size = 0,
};

static rt_thread_t camera_thread_id = RT_NULL;
rt_event_t camera_event = RT_NULL;
uint8_t camera_finish = 0;
uint8_t scan_code_buff[64] = {0};

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == CAMERA_NAME)
    {
        tube_camera_ops.camera_uart_buffer.uart_flg = 1;
        HAL_UARTEx_ReceiveToIdle_IT(tube_camera_ops.camera_handle,
                                    tube_camera_ops.camera_uart_buffer.uart_buf,
                                    sizeof(tube_camera_ops.camera_uart_buffer.uart_buf));
    }
}

static void camera_send_cmd(struct camera_ops *camera_ops_t, uint8_t *pData, uint16_t Size)
{
    HAL_UART_Transmit(camera_ops_t->camera_handle, pData, Size, 0xff);
    while (__HAL_UART_GET_FLAG(camera_ops_t->camera_handle, UART_FLAG_TC) != SET)
        ;
}

static uint8_t camera_send_config(struct camera_ops *camera_ops_t, uint8_t *pData, uint16_t Size)
{
    uint8_t time = 0;
    uint8_t ret = 1;
    camera_ops_t->camera_uart_buffer.uart_flg = 0;
    memset(camera_ops_t->camera_uart_buffer.uart_buf, 0, sizeof(camera_ops_t->camera_uart_buffer.uart_buf));
    HAL_UART_Transmit(camera_ops_t->camera_handle, pData, Size, 0xff);
    while (__HAL_UART_GET_FLAG(camera_ops_t->camera_handle, UART_FLAG_TC) != SET)
        ;
    while (camera_ops_t->camera_uart_buffer.uart_flg != 1)
    {
        time++;
        if (time > 51)
        {
            return 1;
        }
        rt_thread_mdelay(camera_ops_t->read_delay);
    }
    camera_ops_t->camera_uart_buffer.uart_flg = 0;
    ret = memcmp(camera_ops_t->camera_uart_buffer.uart_buf, camera_ack, sizeof(camera_ack));
    if (!ret)
    {
        return 0;
    }
    else
    {
        return 1;
    }
}

int camera_device_set(struct camera_ops *camera_ops_t)
{
    uint8_t ret = 0;
    if (camera_ops_t->camera_mutex == RT_NULL)
    {
        return -1;
    }
    camera_send_cmd(camera_ops_t, &wake_up, sizeof(wake_up));
    rt_thread_mdelay(50);
    rt_mutex_take(camera_ops_t->camera_mutex, RT_WAITING_FOREVER);
    camera_ops_t->camera_uart_buffer.uart_flg = 0;
    rt_memset(camera_ops_t->camera_uart_buffer.uart_buf, 0, sizeof(camera_ops_t->camera_uart_buffer.uart_buf));
    ret = camera_send_config(camera_ops_t, power_no_sleep, sizeof(power_no_sleep));
    ret |= (camera_send_config(camera_ops_t, carriage_no_return, sizeof(carriage_no_return))) << 1;
    ret |= (camera_send_config(camera_ops_t, level_open, sizeof(level_open))) << 2;
    ret |= (camera_send_config(camera_ops_t, power_open_sleep, sizeof(power_open_sleep))) << 3;
    rt_mutex_release(camera_ops_t->camera_mutex);
    if (!ret)
    {
        return 0;
    }
    else
    {
        return -1;
    }
}

int camera_uart_open(struct camera_ops *camera_ops_t)
{
    HAL_StatusTypeDef status;
    camera_ops_t->camera_uart_buffer.uart_flg = 0;
    memset(camera_ops_t->camera_uart_buffer.uart_buf, 0, sizeof(camera_ops_t->camera_uart_buffer.uart_buf));
    __HAL_UART_FLUSH_DRREGISTER(camera_ops_t->camera_handle);
    __HAL_UART_CLEAR_FLAG(camera_ops_t->camera_handle, UART_FLAG_RXNE);
    status = HAL_UARTEx_ReceiveToIdle_IT(camera_ops_t->camera_handle,
                                         camera_ops_t->camera_uart_buffer.uart_buf,
                                         sizeof(camera_ops_t->camera_uart_buffer.uart_buf));
    if (status != HAL_OK)
    {
        return -1;
    }
    return 0;
}

int camera_uart_close(struct camera_ops *camera_ops_t)
{
    HAL_StatusTypeDef status;
    camera_ops_t->camera_uart_buffer.uart_flg = 0;
    memset(camera_ops_t->camera_uart_buffer.uart_buf, 0, sizeof(camera_ops_t->camera_uart_buffer.uart_buf));
    __HAL_UART_FLUSH_DRREGISTER(camera_ops_t->camera_handle);
    __HAL_UART_CLEAR_FLAG(camera_ops_t->camera_handle, UART_FLAG_RXNE);
    status = HAL_UART_AbortReceive(camera_ops_t->camera_handle);
    if (status != HAL_OK)
    {
        return -1;
    }
    return 0;
}

void camera_buffer_reset(struct camera_ops *camera_ops_t)
{
    camera_ops_t->camera_uart_buffer.uart_flg = 0;
    camera_ops_t->camera_uart_buffer.uart_size = 0;
    memset(camera_ops_t->camera_uart_buffer.uart_buf, 0, sizeof(camera_ops_t->camera_uart_buffer.uart_buf));
}

static void camera_thread_entry(void *arg)
{
    rt_err_t ret;
    rt_uint32_t recv_event;
    int device_ret = 0;
    uint8_t camera_state;
    uint16_t tube_time_num = 0;
    while (1)
    {
        ret = rt_event_recv(camera_event, 0xFFFFFFFF,
                            RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
                            CAMERA_EVENT_WAIT_TIME, &recv_event);
        if (ret == RT_EOK)
        {
            if ((recv_event & CAMERA_EVENT_SELF_INSPECTION) != 0)
            {
                device_ret = camera_device_set(&tube_camera_ops);
                if (device_ret != 0)
                {
                    debug_error(LOG_TAG, "tube camera self inspection error\n");
                }
            }
            else if ((recv_event & CAMERA_EVENT_SCAN_TUBE) != 0)
            {
                camera_buffer_reset(&tube_camera_ops);
                tube_time_num = 0;
                camera_state = CAMERA_EVENT_SCAN_TUBE;
            }
        }
        switch (camera_state)
        {
        case CAMERA_EVENT_SCAN_TUBE:
        {
            if (((tube_time_num * CAMERA_EVENT_WAIT_TIME) / CAMERA_SCAN_TIME == 0) || ((tube_time_num * CAMERA_EVENT_WAIT_TIME) / CAMERA_SCAN_TIME == 2))
            {
                CAMERA_OPEN();
                tube_time_num++;
            }
            else
            {
                CAMERA_CLOSE();
                tube_time_num++;
            }
            if (tube_camera_ops.camera_uart_buffer.uart_flg)
            {
                debug_printf(LOG_TAG, "%s\n", tube_camera_ops.camera_uart_buffer.uart_buf);
                CAMERA_CLOSE();
                memset(scan_code_buff, 0, sizeof(scan_code_buff));
                memcpy(scan_code_buff, tube_camera_ops.camera_uart_buffer.uart_buf, sizeof(tube_camera_ops.camera_uart_buffer.uart_buf));
                memset(tube_camera_ops.camera_uart_buffer.uart_buf, 0, sizeof(tube_camera_ops.camera_uart_buffer.uart_buf));
                tube_time_num = 0;
                camera_finish = 1;
                camera_state = CAMERA_EVENT_NO;
            }
            if ((tube_time_num * CAMERA_EVENT_WAIT_TIME) > CAMERA_SCAN_TIME_OUT)
            {
                char a[7]="NULL  ";
                memcpy(scan_code_buff, a, 7);
                debug_warning(LOG_TAG, "tube scan time out\n");
                CAMERA_CLOSE();
                camera_finish = 0;
                tube_time_num = 0;
                camera_state = CAMERA_EVENT_NO;
            }
            break;
        }
        default:
        {
            break;
        }
        }
    }
}

static int camera_thread_init(void)
{
    tube_camera_ops.camera_mutex = rt_mutex_create("tube_camera", RT_IPC_FLAG_PRIO);
    if (tube_camera_ops.camera_mutex == RT_NULL)
    {
        debug_error(LOG_TAG, "tube_camera mutex create error\n");
        return -1;
    }

    camera_event = rt_event_create("camera", RT_IPC_FLAG_PRIO);
    if (camera_event == RT_NULL)
    {
        debug_error(LOG_TAG, "init event failed.\n");
        return -1;
    }
    camera_thread_id = rt_thread_create(CAMERA_THREAD_NAME,
                                        camera_thread_entry, RT_NULL,
                                        CAMERA_STACK_SIZE,
                                        CAMERA_PRIORITY,
                                        CAMERA_TIMESLICE);
    if (camera_thread_id != NULL)
    {
        rt_thread_startup(camera_thread_id);
    }
    else
    {
        return -1;
    }
    return 0;
}

INIT_APP_EXPORT(camera_thread_init);

static int bsp_camera_init(void)
{
    int ret = 0;

    ret = camera_uart_open(&tube_camera_ops);
    if (ret != 0)
    {
        debug_error(LOG_TAG, "tube_camera uart open error\n");
        //        return -1;
    }
    return 0;
}
INIT_DEVICE_EXPORT(bsp_camera_init);

static int camera(int arg, char *argv[])
{
    // camera_uart_open(&tube_camera_ops);
    rt_event_send(camera_event, CAMERA_EVENT_SCAN_TUBE);
    return 0;
}

MSH_CMD_EXPORT(camera, camera device sample);
