#ifndef DRONE_PID_H_
#define DRONE_PID_H_
// Basic PID controller
class PID {
public:
    static constexpr float MAX_RANGE = 400;

    PID(float kp, float ki, float kd) {
        reset();
        setPID(kp, ki, kd);
    }

    inline void reset() {
        error = 0;
        lastError = 0;
        sum = 0;
    }

    inline void setPID(float kp, float ki, float kd) {
        p = kp;
        i = ki;
        d = kd;
    }

    inline float calc(float input, float setpoint) {
        error = input - setpoint;
        sum += error;
        sum = clamp(sum, -MAX_RANGE/i, MAX_RANGE/i);
        float delta = error - lastError;
        lastError = error;
        return clamp((error * p) + (sum * i) + (delta * d), -MAX_RANGE, MAX_RANGE);
    }

private:
    float p;
    float i;
    float d;
    float sum;
    float error;
    float lastError;

    inline float clamp(float val, float min, float max) {
        if (val > max) return max;
        if (val < min) return min;
        return val;
    }
};
#endif