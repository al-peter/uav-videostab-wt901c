#ifndef WT901CTTL_H
#define WT901CTTL_H

#define _USE_MATH_DEFINES
#include <cmath>
#include <QObject>
#include <QSerialPort>
#include <QElapsedTimer>
#include <QByteArray>

struct AttSample {
    double t;
    double roll;
    double pitch;
    double yaw;
};
Q_DECLARE_METATYPE(AttSample)

struct GyroSample {
    double t;
    double wx;
    double wy;
    double wz;
};
Q_DECLARE_METATYPE(GyroSample)

class WT901CTTL : public QObject {
    Q_OBJECT
public:
    explicit WT901CTTL(const QString &portName = "/dev/ttyS3", QObject *parent = nullptr);
    ~WT901CTTL();

    bool openPort(qint32 baudRate = 115200);
    void closePort();

signals:
    void attitudeSample(const AttSample& s); // 0x53 (Angles / AHRS)
    void gyroSample(const GyroSample& g);    // 0x52 (Gyro)

private slots:
    void readData();

private:
    QSerialPort serial;
    QByteArray  buffer;
    QElapsedTimer monot;

    void parsePacket(const QByteArray &data);

    static constexpr double PI = 3.14159265358979323846;
    static double deg2rad(double d){ return d * PI / 180.0; }
};

#endif // WT901CTTL_H
