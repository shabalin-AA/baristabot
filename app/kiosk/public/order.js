// Терминал заказа: меню с корзиной, модалка подтверждения, экраны состояний.

const app = document.getElementById('app');

const INGREDIENT_LABELS = {
  coffee: 'кофе',
  milk: 'молоко',
  water: 'вода',
  cup: 'стакан',
};

let drinks = [];
let backendDown = false;
/** Показан экран успеха: не перерисовываем меню по SSE-событиям. */
let successShown = false;
/** drinkId -> qty */
const cart = new Map();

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

function showServiceError() {
  app.replaceChildren();
  const screen = el('div', 'screen');
  screen.append(el('h2', 'error', 'Сервис недоступен'), el('p', null, 'Повторим автоматически, когда связь восстановится'));
  app.append(screen);
}

function cartCount() {
  let n = 0;
  for (const qty of cart.values()) n += qty;
  return n;
}

function cartTotal() {
  let sum = 0;
  for (const [id, qty] of cart) {
    const drink = drinks.find((d) => d.id === id);
    if (drink) sum += drink.price * qty;
  }
  return sum;
}

function showSuccess(number) {
  app.replaceChildren();
  const screen = el('div', 'screen');
  screen.append(
    el('h2', 'success', 'Спасибо за заказ!'),
    el('div', 'order-number', `№ ${number}`),
    el('p', null, 'Следите за табло выдачи'),
  );
  const ok = el('button', 'primary', 'OK');
  ok.style.marginTop = '24px';
  ok.addEventListener('click', () => {
    cart.clear();
    successShown = false;
    renderDrinks();
  });
  screen.append(ok);
  app.append(screen);
}

function compositionText(drink) {
  return Object.entries(drink.ingredients)
    .map(([id, amount]) => `${INGREDIENT_LABELS[id] ?? id} ${amount}`)
    .join(', ');
}

function renderCartBar() {
  const count = cartCount();
  const bar = el('div', 'cart-bar');
  bar.append(el('div', 'summary', count > 0 ? `В корзине: ${count} шт. на ${cartTotal()} ₽` : 'Корзина пуста'));
  const btn = el('button', 'primary', 'Корзина');
  btn.disabled = count === 0;
  btn.addEventListener('click', openCart);
  bar.append(btn);
  return bar;
}

function renderDrinks() {
  if (backendDown || successShown) return;
  document.querySelector('.cart-fab')?.remove();
  app.replaceChildren();
  const grid = el('div', 'drinks');
  for (const drink of drinks) {
    const card = el('div', `drink${drink.available ? '' : ' disabled'}`);
    card.append(el('h3', null, drink.name), el('div', 'price', `${drink.price} ₽`));
    if (drink.available) {
      card.append(el('div', 'composition', compositionText(drink)));
      const inCart = cart.get(drink.id) ?? 0;
      const controls = el('div', 'qty-controls');
      const minus = el('button', null, '−');
      const plus = el('button', null, '+');
      const qtyLabel = el('span', 'qty', inCart > 0 ? `В корзине: ${inCart}` : '');
      minus.disabled = inCart === 0;
      minus.addEventListener('click', (e) => { e.stopPropagation(); changeQty(drink.id, -1); });
      plus.addEventListener('click', (e) => { e.stopPropagation(); changeQty(drink.id, 1); });
      controls.append(minus, plus, qtyLabel);
      card.append(controls);
    } else {
      const missing = (drink.missing ?? [])
        .map((m) => INGREDIENT_LABELS[m.id] ?? m.id)
        .join(', ');
      card.append(el('div', 'unavailable', `Нет в наличии: ${missing}`));
    }
    grid.append(card);
  }
  app.append(grid);
  // Плавающая кнопка корзины внизу справа
  const count = cartCount();
  const fab = el('button', 'primary cart-fab', count > 0 ? `Корзина · ${count} шт. · ${cartTotal()} ₽` : 'Корзина');
  fab.disabled = count === 0;
  fab.addEventListener('click', openCart);
  document.body.append(fab);
}

function changeQty(drinkId, delta) {
  const next = (cart.get(drinkId) ?? 0) + delta;
  if (next <= 0) cart.delete(drinkId);
  else cart.set(drinkId, next);
  renderDrinks();
}

function openCart() {
  const backdrop = el('div', 'modal-backdrop');
  const modal = el('div', 'modal');
  modal.append(el('h3', null, 'Ваш заказ'));

  for (const [id, qty] of cart) {
    const drink = drinks.find((d) => d.id === id);
    if (!drink) continue;
    const row = el('div', 'cart-item');
    row.append(el('div', 'name', `${drink.name} × ${qty}`));
    row.append(el('div', 'item-price', `${drink.price * qty} ₽`));
    modal.append(row);
  }

  modal.append(el('div', 'price', `Итого: ${cartTotal()} ₽`));

  const actions = el('div', 'actions');
  const cancel = el('button', null, 'Отмена');
  const confirm = el('button', 'primary', 'Подтвердить заказ');
  cancel.addEventListener('click', () => backdrop.remove());
  confirm.addEventListener('click', async () => {
    confirm.disabled = true;
    confirm.textContent = 'Отправка...';
    const items = [...cart].map(([drinkId, qty]) => ({ drinkId, qty }));
    try {
      const resp = await fetch('/orders', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ items }),
      });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const order = await resp.json();
      backdrop.remove();
      cart.clear();
      successShown = true;
      showSuccess(order.number);
      // Меню обновится по SSE-событию drinks_updated, когда пользователь нажмёт OK.
      fetch('/drinks').then((r) => (r.ok ? r.json() : null)).then((list) => { if (list) drinks = list; }).catch(() => {});
    } catch {
      confirm.disabled = false;
      confirm.textContent = 'Подтвердить заказ';
      alert('Не удалось создать заказ. Попробуйте ещё раз.');
    }
  });
  actions.append(cancel, confirm);
  modal.append(actions);
  backdrop.append(modal);
  backdrop.addEventListener('click', (e) => { if (e.target === backdrop) backdrop.remove(); });
  document.body.append(backdrop);
}

async function refreshDrinks() {
  try {
    const resp = await fetch('/drinks');
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
    drinks = await resp.json();
    backendDown = false;
    renderDrinks();
  } catch {
    backendDown = true;
    showServiceError();
  }
}

function connectSSE() {
  const source = new EventSource('/events');
  source.addEventListener('drinks_updated', () => refreshDrinks());
  source.onopen = () => {
    if (backendDown) refreshDrinks(); // связь восстановилась — актуальные данные
  };
  source.onerror = () => {
    // EventSource переподключится сам; показываем экран ошибки, если сервер не отвечает
    fetch('/drinks').catch(() => {
      if (!backendDown) {
        backendDown = true;
        showServiceError();
      }
    });
  };
}

showLoading();
refreshDrinks();
connectSSE();