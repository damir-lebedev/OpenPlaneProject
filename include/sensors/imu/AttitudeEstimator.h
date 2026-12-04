#pragma once
#include <Arduino.h>
#include <math.h>

// ============================================================
// ATTITUDE ESTIMATOR — оценка крена/тангажа/курса
//
// Не зависит от конкретного чипа: принимает ускорение и угловые
// скорости уже в осях самолёта и выдаёт крен/тангаж/рысканье в
// авиационных знаках (roll > 0 — правое крыло вниз, pitch > 0 — нос
// вверх, yaw > 0 — нос вправо).
//
// Состояние — направление "вниз" в осях самолёта (единичный вектор, оси
// FRD: X к носу, Y вправо, Z вниз). Гироскоп поворачивает этот вектор
// (ḋ = d × ω) — это верно при любом крене, а не только около горизонта:
// в развороте с креном 60° гироскоп видит и тангажную скорость, и
// рысканье, а углы Эйлера при этом не меняются. Прежний фильтр складывал
// скорости прямо с углами — в развороте тангаж "уплывал".
//
// Акселерометр — опора, но в развороте он видит не тяжесть, а тяжесть
// плюс центростремительное ускорение: в правильном вираже вектор всегда
// "вниз по оси Z самолёта", и голый акселерометр говорит "крен 0".
// Поэтому из него вычитается a_ц = ω × V (V — скорость вдоль оси X:
// воздушная, иначе путевая GPS; setForwardSpeed()). Скорости нет (0) —
// не вычитается, опору тогда спасает только проверка |a| ≈ 1 g.
//
// Вес опоры: |a| далеко от 1 g (рывок, перегрузка) — меньше, вплоть до
// нуля (ACCEL_GATE_G). Постоянная времени: в манёвре (|ω| > STILL_DPS
// или скорость > STILL_SPEED_MS) — TAU_FLIGHT_S (секунды: гироскоп
// после калибровки уходит на доли °/с, а неточность a_ц не дёргает
// горизонт), на стоянке — TAU_STILL_S (быстро подтянуться).
//
// Рысканье — интеграл скорости курса ψ̇ = (q·sinφ + r·cosφ)/cosθ:
// абсолютной опоры нет, медленно уплывает. Начальное значение задаёт
// setYaw() (например, курс компаса при старте).
//
// Акселерометр видит и разгон: на разбеге 0.5 g вперёд для него — нос
// задран на +27°. Поэтому автовзлёт на время разгона отключает его
// (setAccelCorrection(false)) — крен и тангаж ведёт только гироскоп от
// точно известных стояночных углов. Включили обратно — фильтр сам
// подтягивается к акселерометру.
// ============================================================

class AttitudeEstimator
{
public:

    // Постоянная времени опоры в полёте и на стоянке, с.
    static constexpr float TAU_FLIGHT_S = 2.0f;
    static constexpr float TAU_STILL_S = 0.1f;
    // "Стоянка": вращение медленнее и скорость меньше этих.
    static constexpr float STILL_DPS = 10.0f;
    static constexpr float STILL_SPEED_MS = 3.0f;
    // |a| отличается от 1 g на столько — опора выключена (линейно до нуля).
    static constexpr float ACCEL_GATE_G = 0.3f;

    // Сбросить фильтр: следующий update() начнёт сразу с угла по
    // акселерометру, а не будет "доезжать" до него с нуля.
    void reset()
    {
        initialized = false;
    }

    void setYaw(float yawDegrees)
    {
        yaw = wrap180(yawDegrees);
    }

    // false — акселерометр не опора горизонта, только гироскоп.
    void setAccelCorrection(bool enabled)
    {
        accelCorrection = enabled;
    }

    bool isAccelCorrectionEnabled() const { return accelCorrection; }

    // Скорость вдоль оси X, м/с, для вычета центростремительного
    // ускорения; 0 — неизвестна.
    void setForwardSpeed(float metersPerSecond)
    {
        forwardSpeed = (metersPerSecond > 0.0f && metersPerSecond < 200.0f) ? metersPerSecond : 0.0f;
    }

    float getForwardSpeed() const { return forwardSpeed; }

    // ax/ay/az — ускорение, g, оси самолёта (X к носу, Y влево, Z вверх).
    // rollRate/pitchRate/yawRate — °/с, авиационные знаки (это p, q, r
    // в осях FRD).
    void update(float ax, float ay, float az,
                float rollRate, float pitchRate, float yawRate,
                uint32_t nowUs)
    {
        const float p = rollRate * DEG_TO_RAD_F;
        const float q = pitchRate * DEG_TO_RAD_F;
        const float r = yawRate * DEG_TO_RAD_F;

        // "Вниз" по акселерометру в FRD: d = a_ц/g − f, f = (ax, −ay, −az),
        // a_ц = ω × (V, 0, 0) = (0, r·V, −q·V).
        const float vg = forwardSpeed / GRAVITY;
        float m[3] = { -ax, ay + r * vg, az - q * vg };

        const float dt = (nowUs - lastUpdateUs) / 1000000.0f;
        lastUpdateUs = nowUs;

        if (!initialized)
        {
            // Первый замер — стоянка: без вычета, сразу угол.
            const float m0[3] = { -ax, ay, az };
            if (!normalize(m0, down)) return;
            initialized = true;
            updateAngles();
            return;
        }

        // Пауза (калибровка, зависание шины) — не интегрируем скачок dt.
        if (dt <= 0.0f || dt > MAX_DT_S)
        {
            return;
        }

        // Поворот вектора гироскопом: ḋ = d × ω.
        const float d0 = down[0], d1 = down[1], d2 = down[2];
        down[0] = d0 + (d1 * r - d2 * q) * dt;
        down[1] = d1 + (d2 * p - d0 * r) * dt;
        down[2] = d2 + (d0 * q - d1 * p) * dt;

        if (accelCorrection)
        {
            const float norm = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
            const float trust = 1.0f - fabsf(norm - 1.0f) / ACCEL_GATE_G;
            if (norm > 0.05f && trust > 0.0f)
            {
                const float rateDps = sqrtf(rollRate * rollRate + pitchRate * pitchRate + yawRate * yawRate);
                const bool still = rateDps < STILL_DPS && forwardSpeed < STILL_SPEED_MS;
                float k = trust * dt / (still ? TAU_STILL_S : TAU_FLIGHT_S);
                if (k > 1.0f) k = 1.0f;
                for (int i = 0; i < 3; ++i) down[i] += k * (m[i] / norm - down[i]);
            }
        }
        float unit[3];
        if (normalize(down, unit))
        {
            for (int i = 0; i < 3; ++i) down[i] = unit[i];
        }
        updateAngles();

        // Курс: ψ̇ = (q·sinφ + r·cosφ)/cosθ (у вертикали — не делим на ноль).
        const float phi = roll * DEG_TO_RAD_F, theta = pitch * DEG_TO_RAD_F;
        float ct = cosf(theta);
        if (fabsf(ct) < 0.1f) ct = ct < 0 ? -0.1f : 0.1f;
        const float yawRateEuler = (pitchRate * sinf(phi) + yawRate * cosf(phi)) / ct;
        yaw = wrap180(yaw + yawRateEuler * dt);
    }

    float getRoll() const { return roll; }
    float getPitch() const { return pitch; }
    float getYaw() const { return yaw; }


private:

    static constexpr float MAX_DT_S = 0.1f;
    static constexpr float GRAVITY = 9.80665f;

    // RAD_TO_DEG из Arduino.h — double: умножение на него шло бы в
    // программной двойной точности (у ESP32 аппаратная только float).
    static constexpr float RAD_TO_DEG_F = static_cast<float>(RAD_TO_DEG);
    static constexpr float DEG_TO_RAD_F = static_cast<float>(DEG_TO_RAD);

    float down[3] = { 0, 0, 1 };
    float roll = 0;
    float pitch = 0;
    float yaw = 0;
    float forwardSpeed = 0;

    uint32_t lastUpdateUs = 0;
    bool initialized = false;
    bool accelCorrection = true;

    void updateAngles()
    {
        roll = atan2f(down[1], down[2]) * RAD_TO_DEG_F;
        pitch = atan2f(-down[0], sqrtf(down[1] * down[1] + down[2] * down[2])) * RAD_TO_DEG_F;
    }

    static bool normalize(const float in[3], float out[3])
    {
        const float n = sqrtf(in[0] * in[0] + in[1] * in[1] + in[2] * in[2]);
        if (n < 1e-6f) return false;
        for (int i = 0; i < 3; ++i) out[i] = in[i] / n;
        return true;
    }

    static float wrap180(float angle)
    {
        if (angle > 180) angle -= 360;
        if (angle < -180) angle += 360;
        return angle;
    }
};
