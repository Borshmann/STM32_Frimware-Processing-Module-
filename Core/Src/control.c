#include "plata.h"

#include <math.h>
#include <stdio.h>

/*
 * control.c — экспериментальный демо-контур «тензодатчик → каретка».
 *
 * Идея демо:
 *   - пока сила меньше DEADBAND, каретка стоит;
 *   - при силе выше DEADBAND скорость пропорциональна силе;
 *   - при отпускании (сила ниже RELEASE) каретка возвращается к home;
 *   - крайние точки ограничены программно (home_margin/far_margin);
 *   - при перегрузке выше max_force_g (по умолчанию 2000 г)
 *     движение стопорится, но демо остаётся включённым.
 *
 * Это не финальный PI-регулятор, а отладочная логика для проверки
 * механики, направлений, пределов и связи с MKS.
 */

/*
 * Как устроена система координат и единицы
 * -----------------------------------------
 * position  — абсолютная позиция энкодера MKS, counts.
 *             16384 counts = 1 оборот вала.
 * home_pos  — позиция «покоя» (в текущем станке — дальний край).
 * far_pos   — противоположный край рабочего хода.
 * travel    — ход от home: 0 .. max_travel.
 *             travel = (position - home_pos) * encoder_sign.
 * encoder_sign = +1, если far > home, и -1, если far < home.
 *
 * Сила измеряется в граммах, скорость — в «RPM» MKS.
 * ВАЖНО: «RPM» в F6 — условные единицы драйвера. На этом станке
 * 1 RPM ≈ 2228 counts/s (измерено экспериментально); это зависит
 * от микрошага и механики.
 *
 * Алгоритм одного шага Control_Loop():
 *   1. Раз в 50 мс читаем силу (медиана 5) и позицию MKS.
 *   2. Если сила > deadband — едем от home со скоростью,
 *      пропорциональной силе.
 *   3. Если сила < release — возвращаемся к home.
 *   4. Между release и deadband — стоим (гистерезис).
 *   5. У краёв не доезжаем home_margin/far_margin counts.
 *   6. При перегрузке > max_force_g просто стоп.
 */
/*
 * Период работы контура. 50 мс — компромисс между скоростью реакции
 * и временем чтения NAU7802 (медиана из 5 отсчётов; 80 или 320 SPS —
 * зависит от RATE).
 */
#define CONTROL_PERIOD_MS          50U

/*
 * Режим MOVE: слайдер задаёт абсолютную позицию.
 * 0% — home, 100% — дальний рабочий предел (max_travel - far_margin).
 * Скорость торможения берём из ускорения F6 (180 RPM/s), чтобы
 * каретка плавно подходила к точке без перелёта.
 */
#define CONTROL_MOVE_MAX_RPM       30
#define CONTROL_MOVE_DEADBAND      1000L
#define CONTROL_MOVE_DECEL_RPM_S   180.0f
#define CONTROL_COUNTS_PER_RPM     2228.0f
#define CONTROL_MOVE_HOME_SLOW     20000L
#define CONTROL_MOVE_HOME_RPM      8

/* Запасы по умолчанию. В рабочей конфигурации задаются через MARGIN. */
#define CONTROL_DEFAULT_HOME_MARGIN 300
#define CONTROL_DEFAULT_FAR_MARGIN  1500

/* Аварийный порог силы по умолчанию: 2000 г (датчик YZC-133 на 2 кг).
 * Меняется командой MAXFORCE. */
#define CONTROL_DEFAULT_MAX_FORCE_G 2000.0f

/* Количество отсчётов для медианного фильтра силы. */
#define CONTROL_FILTER_N           5U

/*
 * Защита от удара.
 *
 * Идея: если сила выросла на SHOCK_DELTA_G за время меньше
 * SHOCK_WINDOW_MS (250 мс) и достигла SHOCK_MIN_G, это не плавное
 * нажатие, а удар. Порог — больше 2 кг (2000 г), то есть за
 * пределами штатного диапазона 100–600 г.
 *
 * В ответ отводим каретку в far=0 на максимальной скорости.
 *
 * Тормозить начинаем заранее: max_travel - SHOCK_BRAKE_COUNTS,
 * то есть за 35000 counts до far=0. На 90 RPM с Motor_Stop(acc=200)
 * реальный тормозной путь ~25000–30000 counts, поэтому остаётся
 * резерв до механического края 0.
 *
 * Во время отвода работаем чаще (20 мс), чтобы не проскочить
 * точку начала торможения на высокой скорости.
 * После остановки в 0 ждём CONTROL_SHOCK_HOLD_MS (1 с) и
 * возвращаемся к обычной логике демо — это тестовый режим.
 */
#define CONTROL_SHOCK_PERIOD_MS        20U
#define CONTROL_SHOCK_WINDOW_MS        250U
#define CONTROL_SHOCK_DELTA_G          2000.0f
#define CONTROL_SHOCK_MIN_G            2000.0f
#define CONTROL_SHOCK_BRAKE_COUNTS     35000L
#define CONTROL_SHOCK_STOP_TOLERANCE   1000L
#define CONTROL_SHOCK_HOLD_MS          1000U

/* Модуль 32-битного числа без использования библиотеки math. */
static int32_t control_abs32(int32_t value)
{
  return (value < 0) ? -value : value;
}

/*
 * Читает силу как медиану пяти сырых отсчётов NAU7802.
 *
 * Медиана отбрасывает одиночные импульсные помехи (наводки от мотора
 * и RS485), не внося задержки, как это делает длинное среднее.
 * Возвращает 1 при успехе и 0 при ошибке I2C/АЦП.
 */
static uint8_t control_read_force(Control *control, float *force)
{
  /* Здесь будем хранить пять последних сырых отсчётов АЦП. */
  int32_t values[CONTROL_FILTER_N];
  int32_t temp;
  uint8_t i;
  uint8_t j;

  if (control == NULL || control->sensor == NULL || force == NULL)
  {
    return 0U;
  }

  /* Читаем пять отсчётов подряд. Любая ошибка I2C/АЦП — отдаём 0. */
  for (i = 0U; i < CONTROL_FILTER_N; i++)
  {
    if (!Sensor_ReadRaw(control->sensor, &values[i]))
    {
      return 0U;
    }
  }

  /* Сортировка вставками: массив из 5 элементов, qsort здесь избыточен.
   * После сортировки values[2] — медиана. */
  /* Сортируем массив вставками и берём средний элемент. */
  for (i = 1U; i < CONTROL_FILTER_N; i++)
  {
    temp = values[i];
    j = i;

    while (j > 0U && values[j - 1U] > temp)
    {
      values[j] = values[j - 1U];
      j--;
    }

    values[j] = temp;
  }

  /* Переводим медиану counts → граммы по таре и counts_per_g. */
  *force = Sensor_ConvertToGrams(control->sensor,
                                 values[CONTROL_FILTER_N / 2U]);
  return 1U;
}

/*
 * Пересчитывает направление энкодера и полный ход по заданным home/far.
 *
 * Демо не требует, чтобы home был меньше far: важно только взаимное
 * расположение. Например, сейчас home=258623 (дальний край), far=0
 * (ближний край), поэтому encoder_sign = -1.
 */
static void control_recalc_limits(Control *control)
{
  int32_t diff;

  control->limits_valid = 0U;

  if (!control->home_valid || !control->far_valid)
  {
    return;
  }

  /* Разница может быть отрицательной: home и far задаются как угодно. */
  diff = control->far_pos - control->home_pos;
  /* Знак нужен, чтобы travel всегда рос от home к far. */
  control->encoder_sign = (diff >= 0) ? 1 : -1;
  control->max_travel = control_abs32(diff);

  /* Слишком маленький ход считаем ошибкой конфигурации (защита от
   * случайно одинаковых home/far). */
  if (control->max_travel > 200)
  {
    control->limits_valid = 1U;
  }
}

/* Инициализация контура значениями по умолчанию. Реальные пределы, скорости и
 * пределы задаются командами LIMIT/MARGIN/GAIN/... или командой AUTO. */
void Control_Init(Control *control, Sensor *sensor, Motor *motor)
{
  if (control == NULL)
  {
    return;
  }

  /* Связываем контур с уже созданными датчиком и мотором. */
  control->sensor = sensor;
  control->motor = motor;
  control->active = 0U;
  control->home_valid = 0U;
  control->far_valid = 0U;
  control->limits_valid = 0U;
  control->read_failures = 0U;
  control->jog_failures = 0U;
  control->shock_active = 0U;
  control->shock_holding = 0U;
  control->shock_target_travel = 0;
  control->shock_min_force = 1000000.0f;
  control->shock_window_tick = 0U;
  control->shock_hold_tick = 0U;
  control->home_pos = 0;
  control->far_pos = 0;
  control->max_travel = 0;
  /* Запасы по умолчанию; в рабочем режиме переопределяются MARGIN. */
  control->home_margin = CONTROL_DEFAULT_HOME_MARGIN;
  control->far_margin = CONTROL_DEFAULT_FAR_MARGIN;
  control->encoder_sign = 1;
  control->motor_sign = 1;
  /* Начальные параметры демо. Реальные значения задаёт AUTO или CLI. */
  control->gain_rpm_per_g = 0.20f;
  control->max_rpm = 20;
  control->return_rpm = 1;
  control->deadband_g = 30;
  control->release_g = 15;
  control->max_force_g = CONTROL_DEFAULT_MAX_FORCE_G;
  control->hold_active = 0U;
  control->hold_dir = 1;
  control->target_force_g = 300.0f;
  control->hold_kp = 0.02f;
  control->hold_max_rpm = 5;
  control->hold_deadband_g = 10;
  control->hold_waiting = 0U;
  control->move_active = 0U;
  control->move_target_travel = 0;
  control->move_max_rpm = CONTROL_MOVE_MAX_RPM;
  control->move_deadband_counts = (int16_t)CONTROL_MOVE_DEADBAND;
  control->last_cmd_rpm = 0;
  control->last_position = 0;
  control->last_force_g = 0.0f;
  control->last_tick = 0U;
}

/* Задаёт home (край рабочего хода) и пересчитывает направление/длину хода. */
void Control_SetHome(Control *control, int32_t home)
{
  if (control == NULL)
  {
    return;
  }

  control->home_pos = home;
  control->home_valid = 1U;
  control_recalc_limits(control);
}

/* Задаёт far (противоположный край рабочего хода) и пересчитывает пределы. */
void Control_SetFar(Control *control, int32_t far)
{
  if (control == NULL)
  {
    return;
  }

  control->far_pos = far;
  control->far_valid = 1U;
  control_recalc_limits(control);
}

/* Задаёт программные запасы до краёв в counts. Запас не даёт каретке
 * доехать до механического упора на большой скорости. */
void Control_SetMargins(Control *control, int32_t home, int32_t far)
{
  if (control == NULL)
  {
    return;
  }

  /* Отрицательный запас не имеет смысла. */
  if (home < 0)
  {
    home = 0;
  }
  if (far < 0)
  {
    far = 0;
  }
  /* Ограничиваем сверху, чтобы случайно не задать абсурдный запас. */
  if (home > 200000)
  {
    home = 200000;
  }
  if (far > 200000)
  {
    far = 200000;
  }

  control->home_margin = home;
  control->far_margin = far;
}

/* Задаёт знак мотора: +1 или -1 — направление «от home». */
void Control_SetMotorSign(Control *control, int8_t sign)
{
  if (control == NULL)
  {
    return;
  }

  control->motor_sign = (sign < 0) ? -1 : 1;
}

/* Задаёт прибавку скорости на грамм сверх deadband, RPM/г. */
void Control_SetGain(Control *control, float gain)
{
  if (control == NULL)
  {
    return;
  }

  /* Слишком малый gain делает движение рывковым; слишком большой —
   * опасным. Ограничиваем 0.01..2.0 RPM/г. */
  if (gain < 0.01f)
  {
    gain = 0.01f;
  }
  if (gain > 2.0f)
  {
    gain = 2.0f;
  }

  control->gain_rpm_per_g = gain;
}

/* Ограничивает максимальную скорость движения, 1..100 RPM. */
void Control_SetMaxRpm(Control *control, int16_t rpm)
{
  if (control == NULL)
  {
    return;
  }

  if (rpm < 1)
  {
    rpm = 1;
  }
  /* Верхний предел демо. 100 RPM — уже очень быстро для механики. */
  if (rpm > 100)
  {
    rpm = 100;
  }

  control->max_rpm = rpm;
}

/* Задаёт скорость возврата к home, 1..50 RPM. */
void Control_SetReturnRpm(Control *control, int16_t rpm)
{
  if (control == NULL)
  {
    return;
  }

  if (rpm < 1)
  {
    rpm = 1;
  }
  /* Возврат 1..50 RPM. На 40-50 каретка идёт плавнее, чем на 20:
   * на малой скорости механика даёт рывки/залипания. */
  if (rpm > 50)
  {
    rpm = 50;
  }

  control->return_rpm = rpm;
}

/* Задаёт порог начала движения в граммах. Порог release автоматически
 * подрезается, чтобы оставаться ниже deadband. */
void Control_SetDeadband(Control *control, int16_t grams)
{
  if (control == NULL)
  {
    return;
  }

  /* Слишком маленький deadband ловит шум датчика. */
  if (grams < 2)
  {
    grams = 2;
  }
  if (grams > 500)
  {
    grams = 500;
  }

  control->deadband_g = grams;

  if (control->release_g >= control->deadband_g)
  {
    control->release_g = (int16_t)(control->deadband_g - 1);
  }
}

/* Задаёт порог возврата в граммах. Он не может быть больше deadband. */
void Control_SetRelease(Control *control, int16_t grams)
{
  if (control == NULL)
  {
    return;
  }

  if (grams < 0)
  {
    grams = 0;
  }
  /* release обязан быть строго ниже deadband, иначе получится
   * одновременное «ехать» и «возвращаться». */
  if (grams >= control->deadband_g)
  {
    grams = (int16_t)(control->deadband_g - 1);
  }

  control->release_g = grams;
}

/* Задаёт аварийный порог перегрузки в граммах.
 * Нижняя граница 100 г — рабочий диапазон начинается с 100 г.
 * Верхняя 2000 г — предел тензодатчика YZC-133 (2 кг). */
void Control_SetMaxForce(Control *control, float grams)
{
  if (control == NULL)
  {
    return;
  }

  if (grams < 100.0f)
  {
    grams = 100.0f;
  }
  if (grams > 2000.0f)
  {
    grams = 2000.0f;
  }

  control->max_force_g = grams;
}

/*
 * Включает режим удержания целевого усилия.
 * Требования те же, что и для демо: датчик откалиброван, пределы заданы,
 * целевой вес больше нуля.
 */
uint8_t Control_StartHold(Control *control)
{
  if (control == NULL ||
      control->sensor == NULL ||
      control->motor == NULL ||
      !control->sensor->initialized ||
      !control->sensor->calibrated ||
      !control->limits_valid ||
      control->target_force_g <= 0.0f)
  {
    return 0U;
  }

  control->active = 1U;
  control->hold_active = 1U;
  control->hold_waiting = 1U;
  control->move_active = 0U;
  control->read_failures = 0U;
  control->jog_failures = 0U;
  control->shock_active = 0U;
  control->shock_holding = 0U;
  control->last_cmd_rpm = 0;
  control->last_tick = HAL_GetTick();
  control->last_position = 0;
  control->last_force_g = 0.0f;

  return 1U;
}

/*
 * Включает режим абсолютной позиции по «слайдеру» 0..100%.
 * 0% — home, 100% — max_travel - far_margin.
 * Датчик нужен для защиты по силе, пределы — для безопасного хода.
 */
uint8_t Control_StartMove(Control *control, float percent)
{
  int32_t max_target;
  int32_t target;

  if (control == NULL ||
      control->sensor == NULL ||
      control->motor == NULL ||
      !control->sensor->initialized ||
      !control->sensor->calibrated ||
      !control->limits_valid ||
      control->max_travel <= control->far_margin)
  {
    return 0U;
  }

  if (percent < 0.0f)
  {
    percent = 0.0f;
  }
  if (percent > 100.0f)
  {
    percent = 100.0f;
  }

  max_target = control->max_travel - control->far_margin;
  target = (int32_t)((percent * (float)max_target) / 100.0f + 0.5f);
  if (target < 0)
  {
    target = 0;
  }
  if (target > max_target)
  {
    target = max_target;
  }

  control->active = 1U;
  control->hold_active = 0U;
  control->move_active = 1U;
  control->move_target_travel = target;
  control->move_max_rpm = CONTROL_MOVE_MAX_RPM;
  control->move_deadband_counts = (int16_t)CONTROL_MOVE_DEADBAND;
  control->read_failures = 0U;
  control->jog_failures = 0U;
  control->shock_active = 0U;
  control->shock_holding = 0U;
  control->shock_target_travel = 0;
  control->shock_min_force = 1000000.0f;
  control->shock_window_tick = HAL_GetTick();
  control->shock_hold_tick = 0U;
  control->last_cmd_rpm = 0;
  control->last_tick = HAL_GetTick();
  control->last_position = 0;
  control->last_force_g = 0.0f;

  return 1U;
}

/* Задаёт целевое усилие для HOLD, граммы. */
void Control_SetTarget(Control *control, float grams)
{
  if (control == NULL)
  {
    return;
  }

  if (grams < 10.0f)
  {
    grams = 10.0f;
  }
  if (grams > 1900.0f)
  {
    grams = 1900.0f;
  }

  control->target_force_g = grams;
}

/* Задаёт знак F6, при котором сила растёт: +1 или -1. */
void Control_SetHoldDir(Control *control, int8_t dir)
{
  if (control == NULL)
  {
    return;
  }

  control->hold_dir = (dir < 0) ? -1 : 1;
}

/* Задаёт коэффициент P-регулятора HOLD, RPM на 1 грамм ошибки. */
void Control_SetHoldKp(Control *control, float kp)
{
  if (control == NULL)
  {
    return;
  }

  if (kp < 0.001f)
  {
    kp = 0.001f;
  }
  if (kp > 0.5f)
  {
    kp = 0.5f;
  }

  control->hold_kp = kp;
}

/* Ограничивает скорость в HOLD, 1..30 RPM. */
void Control_SetHoldMaxRpm(Control *control, int16_t rpm)
{
  if (control == NULL)
  {
    return;
  }

  if (rpm < 1)
  {
    rpm = 1;
  }
  if (rpm > 30)
  {
    rpm = 30;
  }

  control->hold_max_rpm = rpm;
}

/* Задаёт зону нечувствительности вокруг цели, граммы. */
void Control_SetHoldDeadband(Control *control, int16_t grams)
{
  if (control == NULL)
  {
    return;
  }

  if (grams < 2)
  {
    grams = 2;
  }
  if (grams > 100)
  {
    grams = 100;
  }

  control->hold_deadband_g = grams;
}

/* Проверяет готовность датчика, мотора и пределов и включает демо. */
uint8_t Control_Start(Control *control)
{
  /* Демо можно включить только если:
   *   - есть датчик и мотор;
   *   - датчик инициализирован и откалиброван;
   *   - заданы и корректны пределы home/far. */
  if (control == NULL ||
      control->sensor == NULL ||
      control->motor == NULL ||
      !control->sensor->initialized ||
      !control->sensor->calibrated ||
      !control->limits_valid)
  {
    return 0U;
  }

  control->active = 1U;
  control->hold_active = 0U;
  control->hold_waiting = 0U;
  control->move_active = 0U;
  control->read_failures = 0U;
  control->jog_failures = 0U;
  control->shock_active = 0U;
  control->shock_holding = 0U;
  control->shock_target_travel = 0;
  control->shock_min_force = 1000000.0f;
  control->shock_window_tick = HAL_GetTick();
  control->shock_hold_tick = 0U;
  control->last_cmd_rpm = 0;
  control->last_tick = HAL_GetTick();
  control->last_position = 0;
  control->last_force_g = 0.0f;

  return 1U;
}

/* Выключает демо и останавливает мотор. */
void Control_Stop(Control *control)
{
  if (control == NULL)
  {
    return;
  }

  /* Снимаем флаг демо и сбрасываем последнюю команду. */
  control->active = 0U;
  control->hold_active = 0U;
  control->hold_waiting = 0U;
  control->move_active = 0U;
  control->last_cmd_rpm = 0;
  control->shock_active = 0U;
  control->shock_holding = 0U;

  if (control->motor != NULL)
  {
    (void)Motor_Stop(control->motor);
  }
}

/* Главный шаг демо:
 *   1) читает силу и позицию;
 *   2) проверяет перегрузку и мягкие пределы;
 *   3) считает целевую скорость;
 *   4) отправляет F6 в MKS только при изменении скорости. */
void Control_Loop(Control *control)
{
  int32_t position = 0;
  int32_t travel;
  float force;
  int16_t target_rpm = 0;

  if (control == NULL || !control->active)
  {
    return;
  }

  /* Работаем не чаще раза в 50 мс. HAL_GetTick() переполняется
   * корректно благодаря беззнаковой разности. */
  if ((HAL_GetTick() - control->last_tick) <
      (control->shock_active ? CONTROL_SHOCK_PERIOD_MS : CONTROL_PERIOD_MS))
  {
    return;
  }

  control->last_tick = HAL_GetTick();

  /* Читаем силу и позицию. Если ошибка — не дёргаем мотор, а считаем
   * количество подряд идущих ошибок. 20 ошибок × 50 мс = 1 с:
   * краткий сбой после homing демо не выключит. */
  if (!control_read_force(control, &force) ||
      !Motor_ReadPosition(control->motor, &position))
  {
    control->read_failures++;

    if (control->read_failures >= 20U)
    {
      Control_Stop(control);
    }
    return;
  }

  control->read_failures = 0U;
  control->last_force_g = force;
  control->last_position = position;

  /* Переводим абсолютную позицию MKS в «ход от home» 0..max_travel.
   * Например, home=258623, far=0, encoder_sign=-1:
   *   position=258623 → travel=0;
   *   position=0      → travel=258623. */
  travel = (position - control->home_pos) * control->encoder_sign;

  /* Защита от ухода за пределы: при ошибке позиции или люфте
   * ограничиваем travel диапазоном 0..max_travel. */
  if (travel < 0)
  {
    travel = 0;
  }
  if (travel > control->max_travel)
  {
    travel = control->max_travel;
  }

  /*
   * Детектор удара.
   *
   * shock_min_force — минимум силы в текущем окне 250 мс.
   * Если сила выросла на 800 г за это окно и достигла 800 г,
   * считаем это ударом, а не плавным нажатием.
   *
   * Окно сбрасывается каждые 250 мс или при новом минимуме:
   * медленный рост силы не должен считаться ударом.
   */
  if (!control->shock_active)
  {
    if (((HAL_GetTick() - control->shock_window_tick) >
         CONTROL_SHOCK_WINDOW_MS) ||
        (force < control->shock_min_force))
    {
      control->shock_min_force = force;
      control->shock_window_tick = HAL_GetTick();
    }

    if ((force >= CONTROL_SHOCK_MIN_G) &&
        ((force - control->shock_min_force) >= CONTROL_SHOCK_DELTA_G))
    {
      int32_t retract_target;

      /* Уходим в far=0. Тормозить начинаем за SHOCK_BRAKE_COUNTS
       * до 0: max_travel - 35000. */
      retract_target = control->max_travel - CONTROL_SHOCK_BRAKE_COUNTS;
      if (retract_target < 0)
      {
        retract_target = 0;
      }

      control->shock_active = 1U;
      control->shock_holding = 0U;
      control->shock_hold_tick = 0U;
      control->hold_active = 0U;
      control->hold_waiting = 0U;
      /* Если ехали по слайдеру — после отвода остаёмся в безопасной
       * точке, а не возвращаемся к старой цели. */
      if (control->move_active)
      {
        control->move_target_travel = retract_target;
      }
      control->shock_target_travel = retract_target;
    }
  }

  if (control->shock_active)
  {
    /*
     * Аварийный отвод в far=0 на максимальной скорости.
     * Тормозить начинаем за SHOCK_BRAKE_COUNTS до 0.
     * После остановки ждём SHOCK_HOLD_MS (1 с), затем
     * возвращаемся к обычной логике. Это тестовый режим.
     */
    if (travel <
        (control->shock_target_travel - CONTROL_SHOCK_STOP_TOLERANCE))
    {
      target_rpm = (int16_t)(control->motor_sign * control->max_rpm);
      control->shock_holding = 0U;
      control->shock_hold_tick = 0U;
    }
    else
    {
      target_rpm = 0;

      if (!control->shock_holding)
      {
        control->shock_holding = 1U;
        control->shock_hold_tick = HAL_GetTick();
      }
      else if ((HAL_GetTick() - control->shock_hold_tick) >=
               CONTROL_SHOCK_HOLD_MS)
      {
        control->shock_active = 0U;
        control->shock_holding = 0U;
        control->shock_hold_tick = 0U;
        control->shock_min_force = 1000000.0f;
        control->shock_window_tick = HAL_GetTick();
        /* MOVE после удара не возвращаем к старой цели: остаёмся
         * в безопасной точке отвода до новой команды со слайдера. */
        if (control->move_active)
        {
          control->move_target_travel = travel;
        }
      }
    }
  }
  /* Перегрузка в любую сторону. Демо не выключаем: когда сила
   * вернётся в норму, логика продолжит работать. */
  else if (force > control->max_force_g || force < -control->max_force_g)
  {
    /* Перегрузка: останавливаем движение, но демо не выключаем —
     * после отпускания датчика логика сможет продолжить работу.
     * В MOVE цель сдвигаем в текущую точку, чтобы не давить снова. */
    if (control->move_active)
    {
      control->move_target_travel = travel;
    }
    if (control->last_cmd_rpm != 0)
    {
      (void)Motor_Stop(control->motor);
      control->last_cmd_rpm = 0;
    }
    return;
  }
  /* Режим HOLD: старт с home и ожидание нажатия.
   *
   * hold_waiting = 1:
   *   - если каретка не у home, возвращаемся на return_rpm;
   *   - у home стоим, пока сила не превысит DEADBAND.
   *
   * После нажатия работает P-регулятор цели:
   *   force < target -> давим в hold_dir (к основанию);
   *   force > target -> отступаем в противоположную сторону (home);
   *   force <= RELEASE -> снова home и ожидание следующего нажатия.
   */
  else if (control->hold_active)
  {
    if (control->hold_waiting)
    {
      if (travel > control->home_margin)
      {
        target_rpm = (int16_t)(-control->motor_sign * control->return_rpm);
      }
      else
      {
        target_rpm = 0;

        if (force >= (float)control->deadband_g)
        {
          control->hold_waiting = 0U;
        }
      }
    }
    else if (force <= (float)control->release_g)
    {
      control->hold_waiting = 1U;

      if (travel > control->home_margin)
      {
        target_rpm = (int16_t)(-control->motor_sign * control->return_rpm);
      }
      else
      {
        target_rpm = 0;
      }
    }
    else
    {
      float error = control->target_force_g - force;
      float abs_error = (error < 0.0f) ? -error : error;

      if (abs_error <= (float)control->hold_deadband_g)
      {
        target_rpm = 0;
      }
      else
      {
        float speed = abs_error * control->hold_kp;
        int8_t travel_dir;

        if (speed < 1.0f)
        {
          speed = 1.0f;
        }
        if (speed > (float)control->hold_max_rpm)
        {
          speed = (float)control->hold_max_rpm;
        }

        if (error > 0.0f)
        {
          target_rpm = (int16_t)(control->hold_dir * (int16_t)speed);
        }
        else
        {
          target_rpm = (int16_t)(-control->hold_dir * (int16_t)speed);
        }

        /* Мягкие пределы: не давим за far и не отступаем за home. */
        travel_dir = (int8_t)(((target_rpm > 0) ? 1 : -1) *
                              control->motor_sign);
        if ((travel_dir > 0) &&
            (travel >= (control->max_travel - control->far_margin)))
        {
          target_rpm = 0;
        }
        if ((travel_dir < 0) && (travel <= control->home_margin))
        {
          target_rpm = 0;
        }
      }
    }
  }
  /* Режим MOVE: абсолютная позиция по слайдеру.
   * Тормозная кривая v = sqrt(2*a*error) даёт плавный подход,
   * без перелёта и без «пилы» вокруг цели. */
  else if (control->move_active)
  {
    int32_t max_target = control->max_travel - control->far_margin;
    int32_t error = control->move_target_travel - travel;
    int32_t abs_error = control_abs32(error);

    if (abs_error <= control->move_deadband_counts)
    {
      target_rpm = 0;
    }
    else
    {
      float speed = sqrtf((2.0f * CONTROL_MOVE_DECEL_RPM_S *
                           (float)abs_error) / CONTROL_COUNTS_PER_RPM);

      if (speed < 1.0f)
      {
        speed = 1.0f;
      }
      if (speed > (float)control->move_max_rpm)
      {
        speed = (float)control->move_max_rpm;
      }

      /* К home подходим медленнее: там нет запаса на перелёт.
       * Ограничение только при движении к home (error < 0), иначе
       * MOVE 10 от home тоже полз бы на 8 RPM весь путь. */
      if ((error < 0) && (travel < CONTROL_MOVE_HOME_SLOW) &&
          (speed > (float)CONTROL_MOVE_HOME_RPM))
      {
        speed = (float)CONTROL_MOVE_HOME_RPM;
      }

      if (error > 0)
      {
        target_rpm = (int16_t)(control->motor_sign * (int16_t)speed);
      }
      else
      {
        target_rpm = (int16_t)(-control->motor_sign * (int16_t)speed);
      }

      /* Жёсткие упоры: не выезжаем за home и за дальний предел. */
      if ((travel >= max_target) && (error > 0))
      {
        target_rpm = 0;
      }
      if ((travel <= 0) && (error < 0))
      {
        target_rpm = 0;
      }
    }
  }
  /* Если сила выше порога — едем от home. Скорость растёт с силой,
   * но ограничена снизу 1 RPM и сверху max_rpm. */
  else if (force >= (float)control->deadband_g)
  {
    if (travel < (control->max_travel - control->far_margin))
    {
      /* Скорость = (сила − deadband) × gain.
       * Пример: 200 г, deadband 30, gain 0.16 → 27.2 RPM. */
      float speed = (force - (float)control->deadband_g) *
                    control->gain_rpm_per_g;

      /* Минимум 1 RPM: MKS F6 не умеет дробные RPM, а 0 означал бы
       * «стоп». Поэтому любое нажатие выше порога уже двигает. */
      if (speed < 1.0f)
      {
        speed = 1.0f;
      }
      /* Верхний предел защищает механику и тормозной путь. */
      if (speed > (float)control->max_rpm)
      {
        speed = (float)control->max_rpm;
      }

      /* motor_sign задаёт, какой знак F6 соответствует движению
       * «от home». На текущем станке это +1. */
      target_rpm = (int16_t)(control->motor_sign * (int16_t)speed);
    }
  }
  /* Сила упала ниже release — возвращаемся к home, пока не дойдём
   * до домашнего запаса. */
  else if (force <= (float)control->release_g)
  {
    /* Возвращаемся, пока не дойдём до домашнего запаса.
     * Если travel уже меньше запаса — стоим, чтобы не бить в home. */
    if (travel > control->home_margin)
    {
      target_rpm = (int16_t)(-control->motor_sign * control->return_rpm);
    }
  }
  /* Сила между release и deadband — гистерезис: стоим на месте. */
  else
  {
    target_rpm = 0;
  }

  /* Нулевая цель — штатная остановка. Повторно STOP не шлём. */
  if (target_rpm == 0)
  {
    if (control->last_cmd_rpm != 0)
    {
      (void)Motor_Stop(control->motor);
      control->last_cmd_rpm = 0;
    }
    return;
  }

  /* Новую скорость отправляем только при изменении цели, чтобы не
   * забивать RS485 одинаковыми F6-командами каждые 50 мс. */
  /* F6 отправляем только при изменении скорости. Если цель та же,
   * MKS продолжает движение сам, а мы не забиваем RS485. */
  if (target_rpm != control->last_cmd_rpm)
  {
    /* acc=180: разгон/торможение примерно 0.34 с до 90 RPM.
     * При аварийном отводе acc=0 — сразу максимальная скорость.
     * При ошибке сбрасываем last_cmd и повторим на следующем шаге. */
    if (!Motor_Jog(control->motor, target_rpm,
                   control->shock_active ? 0U : 180U))
    {
      control->jog_failures++;
      control->last_cmd_rpm = 0;

      if (control->jog_failures >= 20U)
      {
        Control_Stop(control);
      }
      return;
    }

    control->jog_failures = 0U;
    control->last_cmd_rpm = target_rpm;
  }
}

/* Печатает состояние демо для команды CTRL. */
void Control_PrintStatus(Control *control)
{
  int32_t force10;
  int32_t gain100;
  int32_t target_g;
  int32_t error_g;
  int32_t hkp1000;

  if (control == NULL)
  {
    return;
  }

  force10 = (int32_t)(control->last_force_g * 10.0f +
                      ((control->last_force_g >= 0.0f) ? 0.5f : -0.5f));
  gain100 = (int32_t)(control->gain_rpm_per_g * 100.0f + 0.5f);
  target_g = (int32_t)(control->target_force_g + 0.5f);
  error_g = (int32_t)((control->target_force_g - control->last_force_g) +
                      ((control->target_force_g >= control->last_force_g) ?
                       0.5f : -0.5f));
  hkp1000 = (int32_t)(control->hold_kp * 1000.0f + 0.5f);

  printf("DEMO=%s HOLD=%s MOVE=%s force=",
         (control->active && !control->hold_active &&
          !control->move_active) ? "ON" : "OFF",
         control->hold_active ? "ON" : "OFF",
         control->move_active ? "ON" : "OFF");

  if (force10 < 0)
  {
    printf("-%ld.%01ld g",
           (long)((-force10) / 10),
           (long)((-force10) % 10));
  }
  else
  {
    printf("%ld.%01ld g",
           (long)(force10 / 10),
           (long)(force10 % 10));
  }

  printf(" pos=%ld travel=%ld/%ld home=%ld far=%ld",
         (long)control->last_position,
         (long)((control->last_position - control->home_pos) *
                control->encoder_sign),
         (long)control->max_travel,
         (long)control->home_pos,
         (long)control->far_pos);

  printf(" gain=%ld.%02ld maxrpm=%d dir=%d db=%d rel=%d maxf=%ld shock=%d marg=%ld/%ld hold=%s tgt=%ld err=%ld hdir=%d hkp=%ld hmax=%d hdb=%d mtgt=%ld hwait=%d\r\n",
         (long)(gain100 / 100),
         (long)(gain100 % 100),
         (int)control->max_rpm,
         (int)control->motor_sign,
         (int)control->deadband_g,
         (int)control->release_g,
         (long)(control->max_force_g + 0.5f),
         (int)control->shock_active,
         (long)control->home_margin,
         (long)control->far_margin,
         control->hold_active ? "ON" : "OFF",
         (long)target_g,
         (long)error_g,
         (int)control->hold_dir,
         (long)hkp1000,
         (int)control->hold_max_rpm,
         (int)control->hold_deadband_g,
         (long)control->move_target_travel,
         (int)control->hold_waiting);
}
