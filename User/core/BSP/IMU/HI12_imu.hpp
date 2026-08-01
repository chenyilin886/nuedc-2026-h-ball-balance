#ifndef HI12_IMU_HPP
#define HI12_IMU_HPP

#include "HI12Base.hpp"

namespace BSP::IMU
{
    struct HI12Data
    {
        float acc[3];
        float gyro[3];
        float gyro_rpm[3];
        float angle[3];
        float quaternion[4];
        float roll_deg;
        float pitch_deg;
        float yaw_deg;
        float pitch_180; // legacy alias: same as pitch_deg, current IMU pitch without +90 offset
        float yaw_360;
        float add_yaw;
        volatile uint32_t update_count;
        volatile bool verify_ok;
    };

    /**
     * @brief HI12 IMU传感器浮点数数据处理类
     * 
     * 该类用于处理来自HI12 IMU传感器的原始数据，并将其转换为浮点数值
     * 包括加速度、角速度、角度和四元数数据
     */
    class HI12_float : public HI12Base
    { 
        public: 
            HI12Data data;

            /**
             * @brief 构造函数
             * @param huart UART句柄，用于与IMU传感器通信
             */
            HI12_float()
                : data{}, offset(6), acc{0}, gyro{0}, angle{0}, quaternion{0},
                  yaw_track_ready(false), last_angle(0), add_angle(0)
            {
            }

            /**
             * @brief 更新IMU数据
             * @param pData 指向原始数据的指针
             * 
             * 从原始数据中解析出加速度、角速度、角度和四元数信息
             */
            void DataUpdate(uint8_t *pData)
            {
                DataUpdate(pData, 82);
            }

            void DataUpdate(uint8_t *pData, uint16_t Size)
            {
                if(pData == nullptr || Size < 82)
                {
                    data.verify_ok = false;
                    return;
                }

                this->updateTimestamp();
                int frame_start = -1;
                for(int i = 0; i <= (int)Size - 82; i++)
                {
                    if(pData[i] == 0x5A && pData[i+1] == 0xA5)
                    {
                        uint8_t len_low = pData[i+2];
                        uint8_t len_high = pData[i+3];
                        int possible_len = len_low + (len_high << 8);

                        if(possible_len == 76)
                        {
                            frame_start = i;
                            break;
                        }
                    }
                }

                if(frame_start < 0)
                {
                    data.verify_ok = false;
                    return;
                }

                uint8_t *frame = pData + frame_start;
                Verify(frame);
                data.verify_ok = GetVerify();

                if(data.verify_ok)
                {
                    acc[0] = this->R4(frame+offset+12);
                    acc[1] = this->R4(frame+offset+16);
                    acc[2] = this->R4(frame+offset+20);

                    gyro[0] = this->R4(frame+offset+24);
                    gyro[1] = this->R4(frame+offset+28);
                    gyro[2] = this->R4(frame+offset+32);

                    angle[0] = this->R4(frame+offset+48);
                    angle[1] = this->R4(frame+offset+52);
                    angle[2] = this->R4(frame+offset+56);

                    quaternion[0] = this->R4(frame+offset+60);
                    quaternion[1] = this->R4(frame+offset+64);
                    quaternion[2] = this->R4(frame+offset+68);
                    quaternion[3] = this->R4(frame+offset+72);

                    for(int i = 0; i < 3; i++)
                    {
                        data.acc[i] = acc[i];
                        data.gyro[i] = gyro[i];
                        data.gyro_rpm[i] = gyro[i] / 6.0f;
                        data.angle[i] = angle[i];
                    }

                    for(int i = 0; i < 4; i++)
                    {
                        data.quaternion[i] = quaternion[i];
                    }
                    if(!yaw_track_ready)
                    {
                        last_angle = angle[2] + 180.0f;
                        add_angle = 0.0f;
                        yaw_track_ready = true;
                    }

                    data.roll_deg = angle[0];
                    data.pitch_deg = angle[1];
                    data.yaw_deg = angle[2];

                    data.pitch_180 = data.pitch_deg;
                    data.yaw_360 = NormalizeAngle360(angle[2] + 180.0f);
                    data.add_yaw = GetAddYaw();
                    data.update_count++;
                }

            }

            /**
             * @brief 获取加速度数据
             * @param index 索引值 (0:x轴, 1:y轴, 2:z轴)
             * @return 对应轴的加速度值 (单位: g)
             */
            float GetAcc(int index)
            {
                return acc[index];
            }

            /**
             * @brief 获取角速度数据
             * @param index 索引值 (0:x轴, 1:y轴, 2:z轴)
             * @return 对应轴的角速度值 (单位: °/s)
             */
            float GetGyro(int index)
            {
                return gyro[index];
            }

            /**
             * @brief 获取角速度数据
             * @param index 索引值 (0:x轴, 1:y轴, 2:z轴)
             * @return 对应轴的角速度值 (单位: rpm)
             */
            float GetGyroRPM(int index)
            {
                return gyro[index] / 6.0f;
            }

            /**
             * @brief 获取角度数据
             * @param index 索引值 (0:roll, 1:pitch, 2:yaw)
             * @return 原始欧拉角度值 (单位: °)
             */
            float GetAngle(int index)
            {
                return angle[index];
            }

            /**
             * @brief 获取四元数数据
             * @param index 索引值 (0:w, 1:x, 2:y, 3:z)
             * @return 对应分量的四元数值
             */
            float GetQuaternion(int index)
            {
                return quaternion[index];
            }

            const HI12Data &GetData() const
            {
                return data;
            }

            /**
             * @brief 获取当前Pitch角度数据（兼容旧接口名，不加90度偏移）
             * @return 当前IMU Pitch角度值 (单位: °)
             * 
             */
            float GetPitch_180()
            {
                return data.pitch_deg;
            }

            /**
             * @brief 获取Yaw角度数据(0-360)
             * @return 当前IMU Yaw角度值转换到0~360范围 (单位: °)
             * 
             */
            float GetYaw_360()
            {
                return data.yaw_360;
            }
            /**
             * @brief 兼容旧接口：不再重置姿态零点，只重置累计Yaw
             */
            void ResetAngleZero()
            {
                last_angle = angle[2] + 180.0f;
                add_angle = 0.0f;
                yaw_track_ready = true;
            }

            /**
             * @brief 获取累计Yaw角度数据(0-360)
             * @return 对应轴的累计角度值 (单位: °)
             * 
             */
            float GetAddYaw()
            {
                float lastData = this->last_angle;
                float Data = this->angle[2] + 180.0f;

                if (Data - lastData < -180) // 正转
                    this->add_angle += (360 - lastData + Data);
                else if (Data - lastData > 180) // 反转
                    this->add_angle += -(360 - Data + lastData);
                else
                    this->add_angle += (Data - lastData);

                this->last_angle = Data;

                return this->add_angle;
            }
        private:
            float NormalizeAngle180(float deg)
            {
                while(deg > 180.0f)
                {
                    deg -= 360.0f;
                }
                while(deg < -180.0f)
                {
                    deg += 360.0f;
                }
                return deg;
            }

            float NormalizeAngle360(float deg)
            {
                while(deg < 0.0f)
                {
                    deg += 360.0f;
                }
                while(deg >= 360.0f)
                {
                    deg -= 360.0f;
                }
                return deg;
            }

            int offset;              ///< 数据偏移量
            float acc[3];            ///< 加速度数据 [x, y, z]
            float gyro[3];           ///< 角速度数据 [x, y, z]
            float angle[3];          ///< 欧拉角数据 [roll, pitch, yaw]
            float quaternion[4];     ///< 四元数数据 [w, x, y, z]
            bool yaw_track_ready;
            float last_angle;
            float add_angle;
    };

    /**
     * @brief HI12 IMU传感器整型数据
     * 
     * 该类用于处理来自HI12 IMU传感器的原始数据，并将其转换为浮点数值
     * 使用整数解析后再转换为浮点数，适用于特定数据格式
     */
    // class HI12_int : public HI12Base
    // { 
    //     public: 
    //         /**
    //          * @brief 构造函数
    //          * @param huart UART句柄，用于与IMU传感器通信
    //          */
    //         HI12_int() 
    //             : offset(6), acc{0}, gyro{0}, angle{0}, quaternion{0}
    //         {
    //         }
     
    //         /**
    //          * @brief 更新IMU数据
    //          * @param pData 指向原始数据的指针
    //          * 
    //          * 从原始数据中解析出加速度、角速度、角度和四元数信息
    //          * 并将整数数据转换为对应的物理量浮点数值
    //          */
    //         void DataUpdate(uint8_t *pData)
    //         {
    //             this->updateTimestamp();
    //             Verify(pData);
    //             if(GetVerify())
    //             {
    //                 // 解析加速度数据 (单位: g)
    //                 // 原始数据为16位整数，乘以0.00048828转换为g值
    //                 acc[0] = this->Init16(pData+offset+0) * 0.00048828f;
    //                 acc[1] = this->Init16(pData+offset+2) * 0.00048828f;
    //                 acc[2] = this->Init16(pData+offset+4) * 0.00048828f;
                    
    //                 // 解析角速度数据 (单位: °/s)
    //                 // 原始数据为16位整数，乘以0.061035转换为°/s值
    //                 gyro[0] = this->Init16(pData+offset+6)  * 0.061035f;  
    //                 gyro[1] = this->Init16(pData+offset+8)  * 0.061035f;  
    //                 gyro[2] = this->Init16(pData+offset+10) * 0.061035f;  
                    
    //                 // 解析欧拉角数据 (单位: °)
    //                 // 原始数据为32位整数，乘以0.001转换为°值
    //                 angle[0] = this->Init32(pData+offset+18) * 0.001f;  // 使用Init32直接解析32位数据
    //                 angle[1] = this->Init32(pData+offset+22) * 0.001f;
    //                 angle[2] = this->Init32(pData+offset+26) * 0.001f;
                    
    //                 // 解析四元数数据
    //                 // 原始数据为16位无符号整数，乘以0.0001转换为四元数值
    //                 quaternion[0] = this->Uint16(pData+offset+32) * 0.0001f;
    //                 quaternion[1] = this->Uint16(pData+offset+34) * 0.0001f;
    //                 quaternion[2] = this->Uint16(pData+offset+36) * 0.0001f;
    //                 quaternion[3] = this->Uint16(pData+offset+38) * 0.0001f;
    //             }
    //         }

    //         /**
    //          * @brief 获取加速度数据
    //          * @param index 索引值 (0:x轴, 1:y轴, 2:z轴)
    //          * @return 对应轴的加速度值 (单位: g)
    //          */
    //         float GetAcc(int index)
    //         {
    //             return acc[index];
    //         }

    //         /**
    //          * @brief 获取角速度数据
    //          * @param index 索引值 (0:x轴, 1:y轴, 2:z轴)
    //          * @return 对应轴的角速度值 (单位: °/s)
    //          */
    //         float GetGyro(int index)
    //         {
    //             return gyro[index];
    //         }

    //         /**
    //          * @brief 获取角度数据
    //          * @param index 索引值 (0:roll, 1:pitch, 2:yaw)
    //          * @return 对应轴的角度值 (单位: °)
    //          */
    //         float GetAngle(int index)
    //         {
    //             return angle[index];
    //         }

    //         /**
    //          * @brief 获取四元数数据
    //          * @param index 索引值 (0:w, 1:x, 2:y, 3:z)
    //          * @return 对应分量的四元数值
    //          */
    //         float GetQuaternion(int index)
    //         {
    //             return quaternion[index];
    //         }

    //     private:
    //         int offset;              // 数据偏移量
    //         float acc[3];            // 加速度数据 [x, y, z]
    //         float gyro[3];           // 角速度数据 [x, y, z]
    //         float angle[3];          // 欧拉角数据 [roll, pitch, yaw]
    //         float quaternion[4];     // 四元数数据 [w, x, y, z]
    // };
}

#endif
