#include "wt901cttl.h"
#include <QDebug>
#include <QtMath>

static constexpr double GYRO_DPS_PER_LSB = 2000.0 / 32768.0;

WT901CTTL::WT901CTTL(const QString &portName, QObject *parent)
    : QObject(parent), serial(this)
{
    QString p = portName;
    if (p.startsWith("/dev/")) serial.setPortName(p);
    else                       serial.setPortName("/dev/" + p);
    connect(&serial, &QSerialPort::readyRead, this, &WT901CTTL::readData);
    monot.start();
}

WT901CTTL::~WT901CTTL(){ closePort(); }

bool WT901CTTL::openPort(qint32 baudRate){
    serial.setBaudRate(baudRate);
    serial.setDataBits(QSerialPort::Data8);
    serial.setParity(QSerialPort::NoParity);
    serial.setStopBits(QSerialPort::OneStop);
    serial.setFlowControl(QSerialPort::NoFlowControl);
    serial.setReadBufferSize(256);

    if (serial.open(QIODevice::ReadOnly)) {
        qDebug() << "WT901CTTL connected on" << serial.portName() << "@" << baudRate;
        return true;
    }
    qWarning() << "Failed to open WT901CTTL on" << serial.portName()
               << "@ " << baudRate << " : " << serial.errorString();
    return false;
}

void WT901CTTL::closePort(){
    if (serial.isOpen()) {
        serial.close();
        qDebug() << "WT901CTTL disconnected.";
    }
}

void WT901CTTL::readData(){
    buffer.append(serial.readAll());
    if (buffer.size() > 512) { buffer.remove(0, buffer.size() - 256); }

    while (buffer.size() >= 11) {
        if ((unsigned char)buffer[0] == 0x55) {
            QByteArray pkt = buffer.left(11);
            buffer.remove(0, 11);
            parsePacket(pkt);
        } else {
            buffer.remove(0, 1);
        }
    }
}

void WT901CTTL::parsePacket(const QByteArray &d){
    if (d.size() != 11) return;

    // checksum
    quint8 sum = 0;
    for (int i=0; i<10; ++i) sum += (quint8)d[i];
    if (sum != (quint8)d[10]) return;

    const int type = (unsigned char)d[1];

    auto s16 = [&](int lo, int hi)->qint16 {
        return (qint16)(((quint8)d[hi] << 8) | (quint8)d[lo]);
    };

    const double t = monot.elapsed() / 1000.0;

    if (type == 0x52) {
        // -------- Gyro (deg/s), convert to rad/s --------
        const double gx_dps = s16(2,3) * GYRO_DPS_PER_LSB;
        const double gy_dps = s16(4,5) * GYRO_DPS_PER_LSB;
        const double gz_dps = s16(6,7) * GYRO_DPS_PER_LSB;

        GyroSample g;
        g.t  = t;
        g.wx = deg2rad(gx_dps);
        g.wy = deg2rad(gy_dps);
        g.wz = deg2rad(gz_dps);
        emit gyroSample(g);
        return;
    }

    if (type == 0x53) {
        // -------- Angles (deg), convert to rad --------
        const double roll_deg  = s16(2,3) * (180.0/32768.0);
        const double pitch_deg = s16(4,5) * (180.0/32768.0);
        const double yaw_deg   = s16(6,7) * (180.0/32768.0);

        AttSample s;
        s.t     = t;
        s.roll  = deg2rad(roll_deg);
        s.pitch = deg2rad(pitch_deg);
        s.yaw   = deg2rad(yaw_deg);
        emit attitudeSample(s);
        return;
    }

}
