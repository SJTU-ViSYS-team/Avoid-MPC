#ifndef VELOCITY_YAW_CONTROLLER_H
#define VELOCITY_YAW_CONTROLLER_H

class VelocityYawController {
public:
    VelocityYawController();

    void Configure(double timeConstant, double minHorizontalSpeed);
    double Update(double currentYaw, double velocityX, double velocityY,
                  double dt);
    void Reset();

    static double NormalizeAngle(double angle);

private:
    double mTimeConstant;
    double mMinHorizontalSpeed;
    double mYaw;
    bool mInitialized;
};

#endif
