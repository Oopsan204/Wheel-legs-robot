#ifndef VYB_CONTROLLER_H
#define VYB_CONTROLLER_H

#include <Arduino.h>
#include <ArduinoEigenDense.h>
#include "Params.h"
#include "MGServo.h"

/**
 * @class VYBController
 * @brief Class that handles LQR-based operation of the control system
 */
class VYBController
{
private:
  MGServo &ServoRW; ///< Right wheel servo
  MGServo &ServoLW; ///< Left wheel servo

  std::vector<Eigen::Matrix<float, 2, 4>> Ks; ///< Vector of LQR gain matrices
  Eigen::Matrix<float, 2, 4> K;               ///< Currently used LQR gain
  Eigen::Matrix<float, 2, 1> u;               ///< Control input vector

  float iq_factor;       ///< Current conversion factor (A/LSB)
  float torque_constant; ///< Torque constant (Nm/A)
  float LW_factor = 0.001043224f;
  float RW_factor = 0.000857902f;

  float AngleFixRate = 0.1;

  float saturation; ///< input saturation
  Eigen::Matrix<float, 2, 1> saturation_vec;
  const int RW_bias = 12; ///< Bias value for right wheel motor

public:
  float theta_d;
  /**
   * @brief Constructor: Initialize VYBController
   * @param ServoRW_ Right wheel servo object reference
   * @param ServoLW_ Left wheel servo object reference
   */
  VYBController(MGServo &ServoRW_, MGServo &ServoLW_)
      : ServoRW(ServoRW_), ServoLW(ServoLW_)
  {
    theta_d = 0.f;
    // Initialize current and torque constants
    iq_factor = 0.001611328f; // (A/LSB) 3.3 / 2048
    torque_constant = 0.7f;   // (Nm/A) * reduction ratio
    saturation = iq_factor * torque_constant * MAX_TORQUE_COMMAND;
    // saturation_vec << MAX_TORQUE_COMMAND * RW_factor, MAX_TORQUE_COMMAND * LW_factor;
    saturation_vec << MAX_TORQUE, MAX_TORQUE;

    // Initialize LQR gains (hardcoded data insertion)
    Eigen::Matrix<float, 2, 4> mat;
    //////////////////////////////////////////////////////////
    mat << 1.35316904f, 0.14009245f, 0.23358589f, -0.12161902f,
        -1.36517013f, -0.14243867f, -0.23405192f, -0.12179830f;
    Ks.push_back(mat);

    mat << 1.40047216f, 0.14638508f, 0.23369175f, -0.12160757f,
        -1.41285639f, -0.14885450f, -0.23407320f, -0.12184087f;
    Ks.push_back(mat);

    mat << 1.44602994f, 0.15279748f, 0.23382116f, -0.12158976f,
        -1.45881851f, -0.15539539f, -0.23413544f, -0.12186834f;
    Ks.push_back(mat);

    mat << 1.48968650f, 0.15931475f, 0.23397350f, -0.12156787f,
        -1.50289679f, -0.16204545f, -0.23423617f, -0.12188368f;
    Ks.push_back(mat);

    mat << 1.53149557f, 0.16592279f, 0.23414424f, -0.12154222f,
        -1.54514525f, -0.16879039f, -0.23436934f, -0.12188799f;
    Ks.push_back(mat);

    mat << 1.57156576f, 0.17260877f, 0.23432853f, -0.12151281f,
        -1.58567342f, -0.17561742f, -0.23452873f, -0.12188200f;
    Ks.push_back(mat);

    mat << 1.61001973f, 0.17936153f, 0.23452203f, -0.12147964f,
        -1.62460463f, -0.18251548f, -0.23470875f, -0.12186644f;
    Ks.push_back(mat);

    mat << 1.64697959f, 0.18617179f, 0.23472118f, -0.12144289f,
        -1.66206114f, -0.18947534f, -0.23490463f, -0.12184212f;
    Ks.push_back(mat);

    mat << 1.68256117f, 0.19303219f, 0.23492316f, -0.12140290f,
        -1.69815838f, -0.19648966f, -0.23511244f, -0.12180996f;
    Ks.push_back(mat);

    mat << 1.71687199f, 0.19993741f, 0.23512588f, -0.12136017f,
        -1.73300286f, -0.20355303f, -0.23532897f, -0.12177102f;
    Ks.push_back(mat);

    mat << 1.75001117f, 0.20688435f, 0.23532789f, -0.12131532f,
        -1.76669221f, -0.21066222f, -0.23555173f, -0.12172640f;
    Ks.push_back(mat);

    mat << 1.78207150f, 0.21387275f, 0.23552830f, -0.12126915f,
        -1.79931713f, -0.21781670f, -0.23577883f, -0.12167735f;
    Ks.push_back(mat);

    mat << 1.81314599f, 0.22090653f, 0.23572687f, -0.12122289f,
        -1.83096725f, -0.22501991f, -0.23600886f, -0.12162555f;
    Ks.push_back(mat);

    mat << 1.84334794f, 0.22799757f, 0.23592427f, -0.12117958f,
        -1.86174765f, -0.23228239f, -0.23624048f, -0.12157472f;
    Ks.push_back(mat);
    /////////////////////////////////////////////////////////////////
  }

  /**
   * @brief Returns the current control input vector
   * @return Eigen::Matrix<float, 2, 1> u
   */
  Eigen::Matrix<float, 2, 1> getInputVector()
  {
    return u;
  }

  /**
   * @brief Perform motor speed measurement and update measurement vector
   * @param z Vector to store motor speed measurements
   */
  void getMotorSpeedMeasurement(Eigen::Matrix<float, 8, 1> &z)
  {
    z(6) = ServoRW.getMotorSpeed() * M_PI / 180;
    z(7) = ServoLW.getMotorSpeed() * M_PI / 180;
  }

  /**
   * @brief Update motor current measurement
   * @param iq_vec Vector to store motor current measurements
   */
  void getMotorCurrentMeasurement(Eigen::Matrix<float, 2, 1> &iq_vec)
  {
    iq_vec << ServoRW.getMotorIq(), ServoLW.getMotorIq();
  }

  /**
   * @brief Calculate LQR gain K based on current height
   * @param h Current height (m)
   */
  void computeGainK(const float h)
  {
    float temp = (h - HEIGHT_MIN) / 0.01; // Divide the interval by 10mm each
    int idx = static_cast<int>(temp);     // Calculate integer index of the interval

    if (idx >= 0 && idx < static_cast<int>(Ks.size()) - 1)
    {
      // Calculate interpolation ratio
      float ratio = temp - idx; // Ratio of current position within the interval

      // Perform interpolation
      K = Ks.at(idx) * (1.0f - ratio) + Ks.at(idx + 1) * ratio;
    }
    else if (idx < 0)
    {
      // Use minimum value if h is below HEIGHT_MIN
      K = Ks.front();
    }
    else
    {
      // Use maximum value if h is out of range
      K = Ks.back();
    }
  }

  /**
   * @brief Calculate control input vector based on state vectors
   * @param x_d Desired state vector
   * @param x Current state vector
   */
  void computeInput(Eigen::Matrix<float, 4, 1> &x_d, Eigen::Matrix<float, 4, 1> &x)
  {

    // if (x_d(0) - x(0) < 0) {
    //   theta_d -= AngleFixRate * dt;
    // } else {
    //   theta_d += AngleFixRate * dt;
    // }
    // x_d(0) = theta_d;

    u = K * (x_d - x);

    // // Input saturation
    // for (int j = 0; j < 2; j++) {
    //   if (u(j) > saturation) {
    //     u(j) = saturation;
    //   } else if (u(j) < -saturation) {
    //     u(j) = -saturation;
    //   }
    // }
    // Input saturation
    for (int j = 0; j < 2; j++)
    {
      if (u(j) > saturation_vec(j))
      {
        u(j) = saturation_vec(j);
      }
      else if (u(j) < -saturation_vec(j))
      {
        u(j) = -saturation_vec(j);
      }
    }
  }

  /**
   * @brief Send calculated control command to servo
   */
  void sendControlCommand()
  {
    // float u_RW = u(0) / (iq_factor * torque_constant);
    // float u_LW = u(1) / (iq_factor * torque_constant);

    // // Adjust torque issues caused by friction in Right Wheel motor
    // if (u_RW < 0) {
    //   u_RW -= RW_bias;
    // } else if (u_RW > 0) {
    //   u_RW += RW_bias;
    // }

    float u_RW = u(0) / RW_factor;
    float u_LW = u(1) / LW_factor;

    ServoRW.sendTorqueControlCommand(static_cast<int16_t>(u_RW));
    ServoLW.sendTorqueControlCommand(static_cast<int16_t>(u_LW));
  }

  void sendDirectControlCommand(Eigen::Matrix<float, 2, 1> u_)
  {
    float u_RW = u_(0) / (iq_factor * torque_constant);
    float u_LW = u_(1) / (iq_factor * torque_constant);

    // Adjust torque issues caused by friction in Right Wheel motor
    if (u_RW < 0)
    {
      u_RW -= RW_bias;
    }
    else if (u_RW > 0)
    {
      u_RW += RW_bias;
    }

    ServoRW.sendTorqueControlCommand(static_cast<int16_t>(u_RW));
    ServoLW.sendTorqueControlCommand(static_cast<int16_t>(u_LW));
  }

  void sendReadStateCommand()
  {
    ServoRW.sendCommandReadMotorState2();
    ServoLW.sendCommandReadMotorState2();
  }
};

#endif // VYB_CONTROLLER_H
