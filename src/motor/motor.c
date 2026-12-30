#include "motor.h"



/************************************下面为需要修改的部分*******************************************/

static motor_state_s motor_state_port[MOTOR_PORT_NUM][MOTOR_MAX_NUM];


const port_mapping_s port_maping[MOTOR_PORT_NUM] =  // 通道映射表
{
    {
        .port = PORT1,
        .fdcan = &hfdcan1,
        .state = motor_state_port[0],
    },

    // {
    //     .port = PORT2,
    //     .fdcan = &hfdcan2,
    //     .state = motor_state_port[1],
    // },

    // {
    //     .port = PORT3,
    //     .fdcan = &hfdcan3,
    //     .state = motor_state_port[2],
    // },
};

/*******************************************END***************************************************/


p_motor_state_s motor_get_state_pointer1(FDCAN_HandleTypeDef *fdcanHandle)
{
    for (uint8_t i = 0; i < MOTOR_PORT_NUM; i++)
    {
        if (fdcanHandle->Instance == port_maping[i].fdcan->Instance)
        {
            return port_maping[i].state;
        }
    }

    MOTOR_ERR();
    return NULL;
}


p_motor_state_s motor_get_state_pointer2(port_t portx)
{
    for (uint8_t i = 0; i < MOTOR_PORT_NUM; i++)
    {
        if (portx == port_maping[i].port)
        {
            return port_maping[i].state;
        }
    }

    MOTOR_ERR();
    return NULL;
}


FDCAN_HandleTypeDef *motor_get_fdcan_pointer(port_t portx)
{
    for (uint8_t i = 0; i < MOTOR_PORT_NUM; i++)
    {
        if (portx == port_maping[i].port)
        {
            return port_maping[i].fdcan;
        }
    }

    MOTOR_ERR();
    return NULL;
}


/**
 * @brief 获取指定端口和ID的电机状态指针
 * @param portx 指定电机所在的端口，可能的值为 PORT1 或 PORT2
 * @param id 电机 ID
 * @return 返回类型为 `p_motor_state_s` 的指针
 */
p_motor_state_s motor_get_state(port_t portx, uint8_t id)
{
    const uint8_t index = id - 1;

    return &(motor_get_state_pointer2(portx)[index]);
}


/**
 * @brief 解析电机返回信息
 * @param fdcanHandle FDCAN 句柄
 * @param identifier CAN ID
 * @param p_data fdcan 帧数据指针
 * @param len fdcan 数据长度
 */
static void motor_process_state(FDCAN_HandleTypeDef *fdcanHandle, const uint32_t identifier, const uint8_t *p_data, const uint8_t len)
{
    if (p_data == NULL || len == 0U)
    {
        return;
    }

    const uint32_t id_type = (identifier >> 16) & 0x3U;            // bits[17:16]: 数据类型
    const uint8_t  id      = (uint8_t)((identifier >> 8) & 0x7FU); // bits[14:8]: 电机 ID
    const uint8_t  dir     = (uint8_t)((identifier >> 15) & 0x1U); // bit[15]: 1=控制帧, 0=返回帧

    /* motor_process_state 只处理电机返回帧，控制帧直接丢弃 */
    if (dir != 0U)
    {
        return;
    }

    /* 防止无效 ID 导致状态数组越界 */
    if (id < MOTOR_ID_MIN || id > MOTOR_MAX_NUM)
    {
        return;
    }

    p_motor_state_s p_motor_state = motor_get_state_pointer1(fdcanHandle);
    const uint8_t id_index = id - 1;

    switch (p_data[0])
    {
    // ===================== QUERY_MODE_FLAUT_POS_VEL_TQE (0x0B) 响应 =====================
    case QUERY_MODE_FLAUT_POS_VEL_TQE:
    {
        // --------- 按数据类型分发 (TINT16/TINT32/TFLOAT) ---------
        switch (id_type)
        {
        case TINT16:
        {
            int16_t pos = 0, vel = 0, tqe = 0;

            my_memcpy((uint8_t *)&pos, p_data + 3, sizeof(int16_t));
            my_memcpy((uint8_t *)&vel, p_data + 5, sizeof(int16_t));
            my_memcpy((uint8_t *)&tqe, p_data + 7, sizeof(int16_t));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT16);
            break;
        }
        case TINT32:
        {
            int32_t pos = 0, vel = 0, tqe = 0;

            my_memcpy((uint8_t *)&pos, p_data + 3, sizeof(int32_t));
            my_memcpy((uint8_t *)&vel, p_data + 7, sizeof(int32_t));
            my_memcpy((uint8_t *)&tqe, p_data + 11, sizeof(int32_t));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT32);
            break;
        }
        case TFLOAT:
        {
            float pos = 0, vel = 0, tqe = 0;

            my_memcpy((uint8_t *)&pos, p_data + 3, sizeof(float));
            my_memcpy((uint8_t *)&vel, p_data + 7, sizeof(float));
            my_memcpy((uint8_t *)&tqe, p_data + 11, sizeof(float));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].position  = conv_from_turns(pos, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe;
            break;
        }
        default:
            break;
        }
        break;
    }

    // ===================== QUERY_MODE_FLAUT_TEMP_POS_VEL_TQE (0x0C) 响应 =====================
    case QUERY_MODE_FLAUT_TEMP_POS_VEL_TQE:
    {

        // --------- 按数据类型分发 (TINT16/TINT32/TFLOAT) ---------
        switch (id_type)
        {
        case TINT16:
        {
            int16_t pos = 0, vel = 0, tqe = 0, temp_raw = 0;

            my_memcpy((uint8_t *)&temp_raw, p_data + 3, sizeof(int16_t));
            my_memcpy((uint8_t *)&pos,     p_data + 5, sizeof(int16_t));
            my_memcpy((uint8_t *)&vel,     p_data + 7, sizeof(int16_t));
            my_memcpy((uint8_t *)&tqe,     p_data + 9, sizeof(int16_t));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].temp      = (int8_t)temp_int2float(temp_raw, TINT16);  // 0.1°C/LSB
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT16);
            break;
        }
        case TINT32:
        {
            int32_t pos = 0, vel = 0, tqe = 0, temp_raw = 0;

            my_memcpy((uint8_t *)&temp_raw, p_data + 3, sizeof(int32_t));
            my_memcpy((uint8_t *)&pos,     p_data + 7, sizeof(int32_t));
            my_memcpy((uint8_t *)&vel,     p_data + 11, sizeof(int32_t));
            my_memcpy((uint8_t *)&tqe,     p_data + 15, sizeof(int32_t));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].temp      = (int8_t)temp_int2float(temp_raw, TINT32);  // 0.001°C/LSB
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT32);
            break;
        }
        case TFLOAT:
        {
            float pos = 0, vel = 0, tqe = 0, temp_raw = 0;

            my_memcpy((uint8_t *)&temp_raw, p_data + 3, sizeof(float));
            my_memcpy((uint8_t *)&pos,     p_data + 7, sizeof(float));
            my_memcpy((uint8_t *)&vel,     p_data + 11, sizeof(float));
            my_memcpy((uint8_t *)&tqe,     p_data + 15, sizeof(float));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].temp      = (int8_t)temp_int2float(temp_raw, TFLOAT);  // 1°C/LSB
            p_motor_state[id_index].position  = conv_from_turns(pos, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe;
            break;
        }
        default:
            break;
        }
        break;
    }
    // ===================== QUERY_MODE_FLAUT_CD_CQ (0x0D) 响应 =====================
    case QUERY_MODE_FLAUT_CD_CQ:
    {

        // --------- 按数据类型分发 (TINT16/TINT32/TFLOAT) ---------
        switch (id_type)
        {
        case TINT16:
        {
            int16_t i_d = 0, i_q = 0;

            my_memcpy((uint8_t *)&i_d, p_data + 3, sizeof(int16_t));
            my_memcpy((uint8_t *)&i_q, p_data + 5, sizeof(int16_t));

            p_motor_state[id_index].mode    = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault   = p_data[2];
            p_motor_state[id_index].i_d     = cur_int2float(i_d, TINT16);
            p_motor_state[id_index].i_q     = cur_int2float(i_q, TINT16);
            break;
        }
        case TINT32:
        {
            int32_t i_d = 0, i_q = 0;

            my_memcpy((uint8_t *)&i_d, p_data + 3, sizeof(int32_t));
            my_memcpy((uint8_t *)&i_q, p_data + 7, sizeof(int32_t));

            p_motor_state[id_index].mode    = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault   = p_data[2];
            p_motor_state[id_index].i_d     = cur_int2float(i_d, TINT32);
            p_motor_state[id_index].i_q     = cur_int2float(i_q, TINT32);
            break;
        }
        case TFLOAT:
        {
            float i_d = 0, i_q = 0;

            my_memcpy((uint8_t *)&i_d, p_data + 3, sizeof(float));
            my_memcpy((uint8_t *)&i_q, p_data + 7, sizeof(float));

            p_motor_state[id_index].mode    = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault   = p_data[2];
            p_motor_state[id_index].i_d     = i_d;
            p_motor_state[id_index].i_q     = i_q;
            break;
        }
        default:
            break;
        }
        break;
    }


    // ===================== QUERY_FLAUT_POS_VEL_TQE (0x0E) 响应 =====================
    // 返回帧: 查询码(0x0E) | 错误码 | 位置 | 速度 | 力矩, 无模式字段
    // 字段宽度由 CAN ID 类型位决定: TINT16=2B, TINT32/TFLOAT=4B
    case QUERY_FLAUT_POS_VEL_TQE:
    {
        switch (id_type)
        {
        case TINT16:
        {
            int16_t pos = 0, vel = 0, tqe = 0;

            my_memcpy((uint8_t *)&pos, p_data + 2, sizeof(int16_t));
            my_memcpy((uint8_t *)&vel, p_data + 4, sizeof(int16_t));
            my_memcpy((uint8_t *)&tqe, p_data + 6, sizeof(int16_t));

            p_motor_state[id_index].fault     = p_data[1];
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT16);
            break;
        }
        case TINT32:
        {
            int32_t pos = 0, vel = 0, tqe = 0;

            my_memcpy((uint8_t *)&pos, p_data + 2, sizeof(int32_t));
            my_memcpy((uint8_t *)&vel, p_data + 6, sizeof(int32_t));
            my_memcpy((uint8_t *)&tqe, p_data + 10, sizeof(int32_t));

            p_motor_state[id_index].fault     = p_data[1];
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT32);
            break;
        }
        case TFLOAT:
        {
            float pos = 0, vel = 0, tqe = 0;

            my_memcpy((uint8_t *)&pos, p_data + 2, sizeof(float));
            my_memcpy((uint8_t *)&vel, p_data + 6, sizeof(float));
            my_memcpy((uint8_t *)&tqe, p_data + 10, sizeof(float));

            p_motor_state[id_index].fault     = p_data[1];
            p_motor_state[id_index].position  = conv_from_turns(pos, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe;
            break;
        }
        default:
            break;
        }
        break;
    }

    // ===================== QUERY_FLAUT_VBUS_MOS_TEMP_MOTOR_TEMP (0x0F) 响应 =====================
    // 返回帧: 查询码(0x0F) | 总线电压 | MOS管温度 | 电机温度 (无模式、无错误码字段)
    // 字段宽度由 CAN ID 类型位决定: TINT16=2B (总长 7B), TINT32/TFLOAT=4B (总长 13B)
    case QUERY_FLAUT_VBUS_MOS_TEMP_MOTOR_TEMP:
    {
        switch (id_type)
        {
        case TINT16:
        {
            int16_t vbus_raw = 0, mos_temp_raw = 0, motor_temp_raw = 0;

            if (len < 7U)
            {
                break;
            }

            my_memcpy((uint8_t *)&vbus_raw,       p_data + 1, sizeof(int16_t));
            my_memcpy((uint8_t *)&mos_temp_raw,   p_data + 3, sizeof(int16_t));
            my_memcpy((uint8_t *)&motor_temp_raw, p_data + 5, sizeof(int16_t));

            p_motor_state[id_index].vbus      = vol_int2float(vbus_raw, TINT16);
            p_motor_state[id_index].mos_temp  = (int8_t)temp_int2float(mos_temp_raw, TINT16);
            p_motor_state[id_index].temp      = (int8_t)temp_int2float(motor_temp_raw, TINT16);
            break;
        }
        case TINT32:
        {
            int32_t vbus_raw = 0, mos_temp_raw = 0, motor_temp_raw = 0;

            if (len < 13U)
            {
                break;
            }

            my_memcpy((uint8_t *)&vbus_raw,       p_data + 1, sizeof(int32_t));
            my_memcpy((uint8_t *)&mos_temp_raw,   p_data + 5, sizeof(int32_t));
            my_memcpy((uint8_t *)&motor_temp_raw, p_data + 9, sizeof(int32_t));

            p_motor_state[id_index].vbus      = vol_int2float(vbus_raw, TINT32);
            p_motor_state[id_index].mos_temp  = (int8_t)temp_int2float(mos_temp_raw, TINT32);
            p_motor_state[id_index].temp      = (int8_t)temp_int2float(motor_temp_raw, TINT32);
            break;
        }
        case TFLOAT:
        {
            float vbus_raw = 0, mos_temp_raw = 0, motor_temp_raw = 0;

            if (len < 13U)
            {
                break;
            }

            my_memcpy((uint8_t *)&vbus_raw,       p_data + 1, sizeof(float));
            my_memcpy((uint8_t *)&mos_temp_raw,   p_data + 5, sizeof(float));
            my_memcpy((uint8_t *)&motor_temp_raw, p_data + 9, sizeof(float));

            p_motor_state[id_index].vbus      = vbus_raw;
            p_motor_state[id_index].mos_temp  = (int8_t)temp_int2float(mos_temp_raw, TFLOAT);
            p_motor_state[id_index].temp      = (int8_t)temp_int2float(motor_temp_raw, TFLOAT);
            break;
        }
        default:
            break;
        }
        break;
    }

    // ===================== QUERY_MODE_FLAUT_MOS_TEMP_POS_VEL_TQE_BR (0x10) 响应 =====================
    // 返回帧: 查询码 | 模式 | 错误码 | MOS管温度 | 位置 | 速度 | 力矩 | 抱闸情况
    case QUERY_MODE_FLAUT_MOS_TEMP_POS_VEL_TQE_BR:
    {
        switch (id_type)
        {
        case TINT16:
        {
            int16_t mos_temp_raw = 0, pos = 0, vel = 0, tqe = 0;

            if (len < 12U)
            {
                break;
            }

            my_memcpy((uint8_t *)&mos_temp_raw, p_data + 3, sizeof(int16_t));
            my_memcpy((uint8_t *)&pos,          p_data + 5, sizeof(int16_t));
            my_memcpy((uint8_t *)&vel,          p_data + 7, sizeof(int16_t));
            my_memcpy((uint8_t *)&tqe,          p_data + 9, sizeof(int16_t));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].mos_temp  = (int8_t)temp_int2float(mos_temp_raw, TINT16);
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT16);
            p_motor_state[id_index].brake     = p_data[11];
            break;
        }
        case TINT32:
        {
            int32_t mos_temp_raw = 0, pos = 0, vel = 0, tqe = 0;

            if (len < 20U)
            {
                break;
            }

            my_memcpy((uint8_t *)&mos_temp_raw, p_data + 3, sizeof(int32_t));
            my_memcpy((uint8_t *)&pos,          p_data + 7, sizeof(int32_t));
            my_memcpy((uint8_t *)&vel,          p_data + 11, sizeof(int32_t));
            my_memcpy((uint8_t *)&tqe,          p_data + 15, sizeof(int32_t));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].mos_temp  = (int8_t)temp_int2float(mos_temp_raw, TINT32);
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT32), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT32);
            p_motor_state[id_index].brake     = p_data[19];
            break;
        }
        case TFLOAT:
        {
            float mos_temp_raw = 0, pos = 0, vel = 0, tqe = 0;

            if (len < 20U)
            {
                break;
            }

            my_memcpy((uint8_t *)&mos_temp_raw, p_data + 3, sizeof(float));
            my_memcpy((uint8_t *)&pos,          p_data + 7, sizeof(float));
            my_memcpy((uint8_t *)&vel,          p_data + 11, sizeof(float));
            my_memcpy((uint8_t *)&tqe,          p_data + 15, sizeof(float));

            p_motor_state[id_index].mode      = (motor_mode_t)p_data[1];
            p_motor_state[id_index].fault     = p_data[2];
            p_motor_state[id_index].mos_temp  = (int8_t)temp_int2float(mos_temp_raw, TFLOAT);
            p_motor_state[id_index].position  = conv_from_turns(pos, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel, MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe;
            p_motor_state[id_index].brake     = p_data[19];
            break;
        }
        default:
            break;
        }
        break;
    }

    // ===================== QUERY_MODE_BR_TMOS_VBUS_CQ (0x11) 响应 =====================
    // 返回帧(TINT16): 查询码(0x11) | 模式 | 抱闸 | MOS管温度(int8, ×2) | 总线电压(int16, ×10) | Q轴电流(int16, ×10)
    // 固件仅 TINT16 组包, 其它类型不处理
    case QUERY_MODE_BR_TMOS_VBUS_CQ:
    {
        if (id_type == TINT16)
        {
            int16_t vbus_raw = 0, iq_raw = 0;

            if (len < 8U)
            {
                break;
            }

            my_memcpy((uint8_t *)&vbus_raw, p_data + 4, sizeof(int16_t));
            my_memcpy((uint8_t *)&iq_raw,   p_data + 6, sizeof(int16_t));

            p_motor_state[id_index].mode     = (motor_mode_t)p_data[1];
            p_motor_state[id_index].brake    = p_data[2];
            p_motor_state[id_index].mos_temp = (int8_t)((int8_t)p_data[3] / 2);
            p_motor_state[id_index].vbus     = vol_int2float(vbus_raw, TINT16);
            p_motor_state[id_index].i_q      = cur_int2float(iq_raw, TINT16);
        }
        break;
    }

    // ===================== 电机固件版本 (0x04) =====================
    // 返回帧: 04 | patch | minor | major (各1字节)
    case QUERY_FW_VERSION:
    {
        p_motor_state[id_index].version.major = p_data[3];
        p_motor_state[id_index].version.minor = p_data[2];
        p_motor_state[id_index].version.patch = p_data[1];
        break;
    }
    // ===================== 电机型号查询响应 =====================
    case QUERY_MODEL:
    {
        const uint8_t model_len = p_data[1];

        if (model_len > 0 && model_len <= 15 && len >= model_len + 2)
        {
            char model_str[25] = {0};

            // 型号数据为 ASCII 字符直读 (如 0x35='5', 0x5F='_'), 直接复制即可
            for (uint8_t i = 0; i < model_len; i++)
            {
                model_str[i] = (char)p_data[2 + i];
            }

            // 保存电机型号到状态结构体
            my_memcpy((uint8_t *)p_motor_state[id_index].model, (uint8_t *)model_str, sizeof(model_str));
        }
        break;
    }
    case QUERY_SYSTEM:
    {
        if (len >= 2)
        {
            const uint8_t result = p_data[1];

            //  result == 0 表示成功 (03 00), 非 0 表示失败 (03 XX)
            // motor_config_closed_loop 以"非 0"视为确认成功
            // 成功 → ack = 1(非零); 失败 → ack = 0
            p_motor_state[id_index].ack = (result == 0) ? 1 : 0;
        }
        break;
    }
    default:
        break;
    }
}




static FDCAN_RxHeaderTypeDef fdcan_rx_header;
static uint8_t fdcan_rdata[64] = {0};

/**
 * @brief 解析所有 CAN 通道 FIFO 中的电机状态数据
 *
 */
void motor_process_state_all()
{
    for (int i = 0; i < MOTOR_PORT_NUM; i++)
    {
        while (HAL_FDCAN_GetRxMessage(port_maping[i].fdcan, FDCAN_RX_FIFO0, &fdcan_rx_header, fdcan_rdata) == HAL_OK)
        {
            if (fdcan_rx_header.DataLength != 0)
            {
                const uint8_t len = (uint8_t)fdcan_dlc2size(fdcan_rx_header.DataLength);

                motor_process_state(port_maping[i].fdcan, fdcan_rx_header.Identifier, fdcan_rdata, len);
            }
        }
    }
}


