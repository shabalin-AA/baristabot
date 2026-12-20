// Очередь доступа к роботу: у руки одно состояние, поэтому приказы
// выполняются строго последовательно — параллельные заказы не должны
// дрались за одно и то же пространство.
// Аналог withStoreLock() в store.mjs, но для операций робота.

let queue = Promise.resolve();

export function withRobotLock(fn) {
  const result = queue.then(fn);
  queue = result.catch(() => {}); // ошибка одного заказа не ломает очередь
  return result;
}

// Сброс очереди — только в тестах, чтобы заказы не наследовали состояние
// предыдущего теста.
export function resetRobotQueue() {
  queue = Promise.resolve();
}
