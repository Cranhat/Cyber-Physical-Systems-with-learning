#include "KalmanFilter.hpp"

KalmanFilter::KalmanFilter(float estimateProcessNoise, float sensorBiasProcessNoise, float measurementNoise, float initialSensorBiasVariance)
    : estimateProcessNoise(estimateProcessNoise),
      sensorBiasProcessNoise(sensorBiasProcessNoise),
      measurementNoise(measurementNoise),
      sensorBiasVariance(initialSensorBiasVariance)
{
}

float KalmanFilter::update(float imuRate, float encoderMeasurement, float dt)
{
    estimate += (imuRate - sensorBias) * dt;

    estimateVariance += -2.0f * dt * crossCovariance + dt * dt * sensorBiasVariance + estimateProcessNoise;
    crossCovariance -= dt * sensorBiasVariance;
    sensorBiasVariance += sensorBiasProcessNoise;

    const float innovation = encoderMeasurement - estimate;
    const float innovationVariance = estimateVariance + measurementNoise;
    const float estimateGain = estimateVariance / innovationVariance;
    const float sensorBiasGain = crossCovariance / innovationVariance;

    estimate += estimateGain * innovation;
    sensorBias += sensorBiasGain * innovation;

    sensorBiasVariance -= sensorBiasGain * crossCovariance;
    crossCovariance -= estimateGain * crossCovariance;
    estimateVariance -= estimateGain * estimateVariance;

    return estimate;
}

float KalmanFilter::getEstimate() const
{
    return estimate;
}

float KalmanFilter::getSensorBias() const
{
    return sensorBias;
}

void KalmanFilter::setSensorBias(float newSensorBias)
{
    sensorBias = newSensorBias;
}

void KalmanFilter::reset(float startEstimate)
{
    estimate = startEstimate;
    estimateVariance = 0.0f;
    crossCovariance = 0.0f;
}
