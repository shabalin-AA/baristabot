#!/usr/bin/env node
/**
 * Демонстрация движения левой руки OpenArm через MoveIt 2 (Node.js / rclnodejs).
 *
 * JS-аналог demo-move.py: планирование и выполнение идут через action
 * move_action (moveit_msgs/action/MoveGroup) — тот же путь, что и pymoveit2
 * при use_move_group_action=True.
 *
 * Запуск (в distrobox, там где уже работает setup.sh):
 *     cd demo-js && npm install
 *     node demo-move.mjs [home|pose|joint]
 */

import rclnodejs from 'rclnodejs';

const ARM = 'left';
const JOINTS = Array.from({ length: 7 }, (_, i) => `openarm_${ARM}_joint${i + 1}`);
const BASE_LINK = `openarm_${ARM}_base_link`;
const EE_LINK = `openarm_${ARM}_ee_base_link`;
const GROUP = `${ARM}_arm`;

// Целевая точка кисти в системе BASE_LINK.
// В home кисть висит примерно в (0.0, 0.123, -0.436): смещение по Y задано
// самой кинематикой руки. Цель берём в пределах досягаемости рядом с home,
// иначе IK/планировщик не найдут решение и движение не состоится.
const TARGET_POSITION = { x: 0.0, y: 0.123, z: -0.35 };
const TARGET_QUAT = { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

// Целевые позиции суставов (рад) для команды joint.
const TARGET_JOINTS = [0.0, -0.5, 0.0, 1.0, 0.0, 0.3, 0.0];

const PLANNING_ATTEMPTS = 5;
const ALLOWED_PLANNING_TIME = 5.0;
const EXECUTION_TIMEOUT_MS = 30_000;

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/** Ограничение на позицию кисти: сфера заданного радиуса вокруг цели. */
function positionConstraint(x, y, z, tolerance = 0.001, weight = 1.0) {
  return {
    header: { frame_id: BASE_LINK },
    link_name: EE_LINK,
    target_point_offset: { x: 0.0, y: 0.0, z: 0.0 },
    constraint_region: {
      primitives: [{
        type: 0, // SOLID_PRIMITIVE_SPHERE
        dimensions: [tolerance],
      }],
      primitive_poses: [{
        position: { x, y, z },
        orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
      }],
    },
    weight,
  };
}

/** Ограничение на ориентацию кисти (Euler angles, parameterization 0). */
function orientationConstraint(q, tolerance = 0.001, weight = 1.0) {
  return {
    header: { frame_id: BASE_LINK },
    link_name: EE_LINK,
    orientation: q,
    absolute_x_axis_tolerance: tolerance,
    absolute_y_axis_tolerance: tolerance,
    absolute_z_axis_tolerance: tolerance,
    parameterization: 0,
    weight,
  };
}

/** Ограничения на позиции суставов. */
function jointConstraints(positions, tolerance = 0.001, weight = 1.0) {
  return JOINTS.map((name, i) => ({
    joint_name: name,
    position: positions[i],
    tolerance_above: tolerance,
    tolerance_below: tolerance,
    weight,
  }));
}

/**
 * Базовый шаблон запроса MoveGroup — то же, что строит pymoveit2.
 * Пустые goal_constraints/path_constraints обязательны для валидации запроса.
 */
function makeGoal(MoveGroup) {
  const goal = new MoveGroup.Goal();
  goal.request.workspace_parameters.header.frame_id = BASE_LINK;
  goal.request.workspace_parameters.min_corner = { x: -1.0, y: -1.0, z: -1.0 };
  goal.request.workspace_parameters.max_corner = { x: 1.0, y: 1.0, z: 1.0 };
  goal.request.goal_constraints = [{}];
  goal.request.path_constraints = {};
  goal.request.pipeline_id = '';
  goal.request.planner_id = '';
  goal.request.group_name = GROUP;
  goal.request.num_planning_attempts = PLANNING_ATTEMPTS;
  goal.request.allowed_planning_time = ALLOWED_PLANNING_TIME;
  goal.request.max_velocity_scaling_factor = 0.5;
  goal.request.max_acceleration_scaling_factor = 0.5;
  goal.request.max_cartesian_speed = 0.0;
  goal.planning_options.plan_only = false;
  return goal;
}

/**
 * Отправить цель и дождаться её завершения.
 * Возвращает true, если MoveIt успешно спланировал и выполнил движение.
 */
async function move(actionClient, goal, label) {
  const handle = await actionClient.sendGoal(goal);
  if (!handle.isAccepted()) {
    console.log(`  ❌ ${label}: цель отклонена`);
    return false;
  }

  // Таймер обязательно очищаем: оставленный setTimeout держит event loop
  // и процесс не выходит после завершения движения.
  let timeoutId = null;
  const timeout = new Promise((resolve) => {
    timeoutId = setTimeout(async () => {
      await handle.cancelGoal();
      resolve(null);
    }, EXECUTION_TIMEOUT_MS);
  });

  let result;
  try {
    result = await Promise.race([handle.getResult(), timeout]);
  } finally {
    clearTimeout(timeoutId);
  }

  if (result === null) {
    console.log(`  ❌ ${label}: таймаут выполнения`);
    return false;
  }

  const code = result?.error_code?.val;
  if (handle.isSucceeded() && code === 1) { // MoveItErrorCodes.SUCCESS
    console.log(`  ✅ ${label}`);
    return true;
  }
  console.log(`  ❌ ${label}: код ошибки MoveIt = ${code}`);
  return false;
}

async function main() {
  const commands = process.argv.slice(2);
  const selected = commands.length > 0 ? commands : ['home', 'pose', 'joint'];

  await rclnodejs.init();
  const node = rclnodejs.createNode('barista_move_js');
  // spin() поднимает нативный воркер-поток, который переживает shutdown();
  // без stop() процесс не выходит после завершения main().
  let spinning = false;

  const MoveGroup = rclnodejs.require('moveit_msgs/action/MoveGroup');
  const JointState = rclnodejs.require('sensor_msgs/msg/JointState');

  const actionClient = new rclnodejs.ActionClient(node, MoveGroup, 'move_action');

  // Без spin колбэки подписки и action-клиента не обрабатываются —
  // скрипт зависнет, не получая ни joint_states, ни результата цели.
  rclnodejs.spin(node);
  spinning = true;

  // Состояние суставов нужно, чтобы планировщик стартовал из текущего
  // положения, а не из нулей (иначе первая цель часто недостижима).
  // QoS joint_state_broadcaster — best_effort, поэтому подписка тоже.
  let latestJointState = null;
  const jointStateQos = new rclnodejs.QoS(
    rclnodejs.QoS.HistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    rclnodejs.QoS.ReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
  );
  node.createSubscription(JointState, '/joint_states', jointStateQos, (msg) => {
    latestJointState = msg;
  });

  const waitForServer = await actionClient.waitForServer(15_000);
  if (!waitForServer) {
    console.log('❌ move_action недоступен: проверь, что setup.sh запущен.');
    process.exitCode = 1;
    actionClient.destroy();
    stopAndDestroy(node, spinning);
    await rclnodejs.shutdown();
    return;
  }

  // Ждём первый кадр joint_states.
  const jointStateDeadline = Date.now() + 15_000;
  while (latestJointState === null && Date.now() < jointStateDeadline) {
    await sleep(100);
  }
  if (latestJointState === null) {
    console.log('❌ Нет данных /joint_states: проверь joint_state_broadcaster.');
    process.exitCode = 1;
    actionClient.destroy();
    stopAndDestroy(node, spinning);
    await rclnodejs.shutdown();
    return;
  }

  for (const command of selected) {
    console.log(`\n🎯 ${command}`);
    const goal = makeGoal(MoveGroup);

    // Свежий снимок суставов на каждый запрос.
    goal.request.start_state.joint_state = {
      name: latestJointState.name,
      position: Array.from(latestJointState.position),
      velocity: Array.from(latestJointState.velocity),
      effort: Array.from(latestJointState.effort),
    };

    let ok = false;
    if (command === 'home') {
      goal.request.goal_constraints = [{
        joint_constraints: jointConstraints(new Array(JOINTS.length).fill(0.0)),
      }];
      ok = await move(actionClient, goal, 'вернуться в home');
    } else if (command === 'pose') {
      goal.request.goal_constraints = [{
        position_constraints: [
          positionConstraint(TARGET_POSITION.x, TARGET_POSITION.y, TARGET_POSITION.z),
        ],
        orientation_constraints: [orientationConstraint(TARGET_QUAT)],
      }];
      ok = await move(
        actionClient, goal,
        `кисть в (${TARGET_POSITION.x}, ${TARGET_POSITION.y}, ${TARGET_POSITION.z})`,
      );
    } else if (command === 'joint') {
      goal.request.goal_constraints = [{
        joint_constraints: jointConstraints(TARGET_JOINTS),
      }];
      ok = await move(actionClient, goal, `суставы в ${TARGET_JOINTS}`);
    } else {
      console.log(`  ⚠️ неизвестная команда: ${command}`);
    }

    if (!ok) {
      process.exitCode = 1;
    }
    await sleep(500);
  }

  actionClient.destroy();
  stopAndDestroy(node, spinning);
  await rclnodejs.shutdown();
}

function stopAndDestroy(node, spinning) {
  if (spinning) {
    node.stop();
  }
  node.destroy();
}

main().catch(async (error) => {
  console.error(`Ошибка: ${error?.stack ?? error}`);
  await rclnodejs.shutdown().catch(() => {});
  process.exitCode = 1;
});