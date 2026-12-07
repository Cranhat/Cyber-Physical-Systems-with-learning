#pragma once

/*
2-state linear Kalman filter fusing an IMU rate sensor with encoders.
State x = [estimate, sensorBias]: IMU rate (minus bias) is integrated in prediction,
encoder measurement corrects the estimate in update.
Used for heading (gyroscope Z) and velocity (accelerometer).
*/
class KalmanFilter
{
public:
    KalmanFilter(float estimateProcessNoise, float sensorBiasProcessNoise, float measurementNoise, float initialSensorBiasVariance);

    float update(float imuRate, float encoderMeasurement, float dt);

    float getEstimate() const;
    float getSensorBias() const;
    void setSensorBias(float newSensorBias);

    void reset(float startEstimate = 0.0f);

private:
    const float estimateProcessNoise;
    const float sensorBiasProcessNoise;
    const float measurementNoise;

    float estimate{0.0f};
    float sensorBias{0.0f};
    
    float estimateVariance{0.0f};
    float crossCovariance{0.0f};
    float sensorBiasVariance{0.0f};
};
