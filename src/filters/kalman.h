#ifndef KALMAN_H
#define KALMAN_H

// One-dimensional Kalman filter for a level that is constant apart from noise.
// The first reading after a reset is taken as it is.
class KalmanFilter {
public:
    KalmanFilter(float processNoise, float measurementNoise)
        : process_(processNoise), measurement_(measurementNoise) {}

    void reset() { started_ = false; }

    float filter(float z) {
        if (!started_) {
            started_ = true;
            x_ = z;
            cov_ = measurement_;
            return x_;
        }
        const float predicted = cov_ + process_;
        const float gain = predicted / (predicted + measurement_);
        x_ += gain * (z - x_);
        cov_ = predicted - gain * predicted;
        return x_;
    }

private:
    float process_;
    float measurement_;
    float x_ = 0;
    float cov_ = 0;
    bool started_ = false;
};

#endif  // KALMAN_H
