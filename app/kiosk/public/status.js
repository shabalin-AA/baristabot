// Терминал выдачи: номера заказов со статусами. Выдачу подтверждает
// оператор (или в будущем физический датчик) через POST /orders/:number/serve.

const app = document.getElementById('app');

/** @type {Map<number, object>} номер -> заказ */
const orders = new Map();
let offline = false;

function el(tag, className, text) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (text !== undefined) node.textContent = text;
  return node;
}

function showLoading() {
  app.replaceChildren();
  const screen = el('div', 'screen');
  screen.append(el('div', 'spinner'), el('p', null, 'Загрузка...'));
  app.append(screen);
}

function showOffline() {
  offline = true;
  render();
}

const STATUS_LABELS = {
  cooking: 'Готовится',
  ready: 'Готов! Заберите',
  failed: 'Ошибка',
};

function renderOrder(order) {
  const card = el('div', `order ${order.status === 'ready' ? 'ready' : order.status === 'failed' ? 'failed' : ''}`);

  const row = el('div', 'row');
  row.append(el('div', 'number', `№ ${order.number}`), el('div', 'status', STATUS_LABELS[order.status] ?? order.status));
  card.append(row);

  if (order.status === 'cooking') {
    const stepText = order.currentAction
      ? `${order.currentAction} (${order.step} из ${order.totalSteps})`
      : `Шаг ${order.step} из ${order.totalSteps}`;
    card.append(el('div', 'step', stepText));
    const bar = el('div', 'progress');
    const fill = el('div');
    fill.style.width = `${order.totalSteps ? (order.step / order.totalSteps) * 100 : 0}%`;
    bar.append(fill);
    card.append(bar);
  }

  if (order.status === 'ready') {
    // Кнопка имитирует срабатывание датчика в зоне выдачи.
    const serve = el('button', 'primary', 'Выдан');
    serve.style.marginTop = '14px';
    serve.addEventListener('click', async () => {
      serve.disabled = true;
      try {
        await fetch(`/orders/${order.number}/serve`, { method: 'POST' });
      } catch {
        serve.disabled = false;
      }
    });
    card.append(serve);
  }
  return card;
}

function render() {
  app.replaceChildren();

  if (offline) {
    app.append(el('div', 'offline', 'Проверяем статус...'));
    if (orders.size === 0) return;
  }

  if (orders.size === 0) {
    app.append(el('div', 'empty', 'Нет активных заказов'));
    return;
  }

  const list = el('div', 'orders');
  const sorted = [...orders.values()].sort((a, b) => a.number - b.number);
  for (const order of sorted) list.append(renderOrder(order));
  app.append(list);
}

function upsertOrder(order) {
  orders.set(order.number, { ...orders.get(order.number), ...order });
  render();
}

function removeOrder(number) {
  orders.delete(number);
  render();
}

async function refreshOrders() {
  try {
    const resp = await fetch('/orders');
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    const list = await resp.json();
    orders.clear();
    for (const order of list) orders.set(order.number, order);
    offline = false;
    render();
  } catch {
    showOffline();
  }
}

function connectSSE() {
  const source = new EventSource('/events');

  source.addEventListener('order_created', (e) => upsertOrder(JSON.parse(e.data)));
  source.addEventListener('order_updated', (e) => upsertOrder(JSON.parse(e.data)));
  source.addEventListener('order_ready', (e) => upsertOrder(JSON.parse(e.data)));
  source.addEventListener('order_failed', (e) => upsertOrder(JSON.parse(e.data)));
  source.addEventListener('order_served', (e) => removeOrder(JSON.parse(e.data).number));

  source.onopen = () => {
    if (offline) refreshOrders(); // связь восстановилась — актуальные данные
  };

  source.onerror = () => {
    // EventSource переподключится сам; если сервер не отвечает — показываем офлайн
    fetch('/orders').catch(() => showOffline());
  };
}

showLoading();
refreshOrders();
connectSSE();