# Pick & Place: выжимка сессии 2026-12-27

Состояние: код написан и проверен по синтаксису и загрузке конфига; не работает

## Грабли и как решались

### 1. `MoveItErrorCodes.SUCCESS == 1`, а не 0 — главная ошибка
Симптом: все 19 кандидатов «не проходят проверку IK», хотя достижимы.
Причина: `if response.error_code.val != 0:` отбрасывал **успешные** решения.
Решение: константа `IK_SUCCESS_CODE = 1` в `grasp_generator.py`.

Коды из `moveit_msgs/msg/MoveItErrorCodes.msg` (Humble):
`SUCCESS=1`, `TIMED_OUT=-6`, `NO_IK_SOLUTION=-31`, `GOAL_VIOLATES_PATH_CONSTRAINTS=-13`,
`INVALID_GROUP_NAME=-15`, `INVALID_LINK_NAME=-18`, `FRAME_TRANSFORM_FAILURE=-21`.

⚠️ Сервис `compute_ik` возвращает **только**: `SUCCESS`, `NO_IK_SOLUTION`,
`FRAME_TRANSFORM_FAILURE`, `INVALID_LINK_NAME`, `INVALID_GROUP_NAME`.
Других кодов в этом пути нет — «код=1» в логе означает успех.

### 2. KDL в Humble не читает `kinematics_solver_timeout`
Правка таймаута в `kinematics.yaml` / ланче на `compute_ik` **не влияет**:
`initialize()` KDL-плагина читает только `max_solver_iterations`, `epsilon`,
`orientation_vs_position`, `position_only_ik`, `joint_weights`.

Реальный таймаут — поле `IKRequest.timeout`, move_group передаёт его в
`setFromIK(...)`. Проставляется в `grasp_generator._apply_solver_timeout()`
из `grasp.ik.solver_timeout_sec` (`config/grasp_params.yaml`).

⚠️ `getPositionIK` вызывает `searchPositionIK(timeout=0.0)`: при `timeout=0`
KDL делает **ровно одну попытку от сида**, без случайных перезапусков.
При `timeout>0` после неудачи пересевает позу случайными значениями.

### 3. `pymoveit2.compute_ik()` жёстко включает `avoid_collisions=True`
Точка `grasp` намеренно попадает в объект → пред-проверка ломается.
Решение: прямой вызов сервиса `moveit_msgs/srv/GetPositionIK` с
`avoid_collisions=false` (путь по умолчанию, `grasp.ik.use_service: true`).

### 4. Пустой `robot_state` в IK-запросе
Симптом: в логе move_group ×35 `Found empty JointState message`, все IK →
`NO_IK_SOLUTION`.
Решение: собственная подписка на `/joint_states` (QoS BEST_EFFORT) +
`_start_state()` с фолбэком на home (нули).

### 5. `src/` в `.gitignore`
`glob` и поиск по умолчанию пропускают `src/` целиком. Нужен
`respect_git_ignore=false` или `grep -rn` по пути.

### 6. Опровергнутая гипотеза: `ik_link_name`
Кадр `ee_base_link` **совпадает с `link7`** (FK по URDF = `compute_fk`:
`[0.212, 0.123, -0.229]`, `-Z = [1.00, -0.00, -0.06]`). Передавать
`ik_link_name` не нужно — в конфиге `ik_link: ""` (пустая строка = не
передавать поле, MoveIt берёт конечное звено группы сам).

### 7. Мелочи, отъевшие время
- bash heredoc ломается в `run_shell_command` — скрипты писать через `write_file`.
- `docs.ros.org` закрыт Anubis — источники брать с `raw.githubusercontent.com`.
- `grasp.cost.joint_deviation_weight` загрузчик читал по пути `grasp.joint_deviation_weight`
  (default 1.0) — исправлено на `raw.get("cost", raw)`.

## Ключевые числа проекта

- Рабочая зона руки: ee по z ∈ `[−0.436, +0.436]` в `base_link`, радиус до 0.558 м.
- Стакан: world `[0.40, 0.40, 0.452]` → в `base_link` ≈ `[0.4, 0.37, -0.245]`.
- Веер side: 19 кандидатов (шаг 10°, до ±90°); top: 13 (шаг 15°).
- Все 19 side-кандидатов **достижимы** (проверено собственным аналитическим
  DLS-IK: `J_pos = z_j × (p − o_j)`, `J_rot = z_j`, ошибка < 1 мм, < 0.01°).

## Что где лежит

| Файл | Роль |
| :--- | :--- |
| `config/grasp_params.yaml` | единственный источник констант; `{arm}` подставляется |
| `app/py/grasp_config.py` | загрузчик конфига (`load_params()`) |
| `app/py/grasp_generator.py` | SIDE/TOP_GRASP, веер yaw, сквозная проверка IK, `self_test()` |
| `app/py/scene_manager.py` | TF world→base_link, CollisionObject, attach/detach |
| `app/py/pick_place_executor.py` | open → pre_grasp → grasp → attach+close → lift |
| `app/py/demo_pick_place.py` | демо новой архитектуры |
| `scripts/demo-pick-place.sh` | запуск (внутри distrobox `ros2-humble`) |

Конфиг, проверенный фактической загрузкой: `ik_link=''`, `solver_timeout_sec=0.5`,
`timeout_sec=3.0`, `avoid_collisions=false`, `joint_deviation_weight=1.0`.

## Следующие шаги

1. **Запустить `./scripts/demo-pick-place.sh`** — единственный непроверенный
   шаг. Ожидается: самотест FK→IK `OK`, кандидат `delta=+0.0°` проходит
   предпроверку, цепочка `open → pre_grasp → grasp → attach+close → lift`.
2. Если IK медленный (19 × 3 точки × до 0.5 с пересевов) — уменьшить
   `grasp.ik.solver_timeout_sec`.
3. `--no-ik-check` в `demo_pick_place.py` парсится, но не используется.
4. Перебор `group_name × ik_link_name` в `self_test()` — теперь срабатывает
   только при отказе; решить, оставлять ли.
