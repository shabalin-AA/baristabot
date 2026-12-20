// Бэкенд киоска: статика, REST API и SSE.

import express from 'express';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { getDrinks, validateRecipes } from './store.mjs';
import { addClient, broadcast, watchIngredients } from './sse.mjs';
import { createOrchestrator } from './orchestrator.mjs';

const ROOT = path.dirname(fileURLToPath(import.meta.url));
const PORT = process.env.PORT ?? 3000;

const app = express();
app.use(express.json());
app.use(express.static(path.join(ROOT, 'public')));

const orchestrator = createOrchestrator();
setInterval(() => orchestrator.checkStuck(), 10 * 1000).unref();
watchIngredients();

// Валидация рецептов при старте: неизвестные ингредиенты и ингредиенты без
// метаданных логируются, чтобы проблема конфигурации была видна сразу.
validateRecipes().catch((err) => console.error('Валидация рецептов не выполнена:', err));

app.get('/drinks', async (req, res) => {
  try {
    res.json(await getDrinks());
  } catch (err) {
    console.error('GET /drinks', err);
    res.status(500).json({ error: 'Внутренняя ошибка' });
  }
});

// Создание заказа: items — [{ drinkId, qty }], несколько позиций и количество.
app.post('/orders', async (req, res) => {
  const { items } = req.body ?? {};
  if (!Array.isArray(items) || items.length === 0) {
    res.status(400).json({ error: 'Не передан список позиций (items)' });
    return;
  }
  for (const item of items) {
    if (!item || typeof item.drinkId !== 'string' || !Number.isInteger(item.qty) || item.qty < 1) {
      res.status(400).json({ error: 'Некорректная позиция: нужен drinkId и qty >= 1' });
      return;
    }
  }
  try {
    const order = await orchestrator.createOrder(items);
    res.status(201).json(order);
  } catch (err) {
    if (err.code === 409) {
      res.status(409).json({ error: err.message, details: err.details });
    } else if (err.code === 404) {
      res.status(404).json({ error: err.message });
    } else {
      console.error('POST /orders', err);
      res.status(500).json({ error: 'Внутренняя ошибка' });
    }
  }
});

// Выдача заказа: сейчас — ручной вызов (имитация), затем физический датчик.
app.post('/orders/:number/serve', async (req, res) => {
  const number = Number.parseInt(req.params.number, 10);
  if (!Number.isInteger(number)) {
    res.status(400).json({ error: 'Некорректный номер заказа' });
    return;
  }
  try {
    const order = await orchestrator.serveOrder(number);
    res.json(order);
  } catch (err) {
    if (err.code === 409) {
      res.status(409).json({ error: err.message });
    } else if (err.code === 404) {
      res.status(404).json({ error: err.message });
    } else {
      console.error('POST /orders/:number/serve', err);
      res.status(500).json({ error: 'Внутренняя ошибка' });
    }
  }
});

app.get('/orders', (req, res) => {
  res.json(orchestrator.listOrders());
});

app.get('/events', (req, res) => addClient(res));

// Терминал выдачи удобнее открывать по короткому адресу /status
app.get('/status', (req, res) => res.sendFile(path.join(ROOT, 'public', 'status.html')));

app.listen(PORT, () => {
  console.log(`Киоск запущен: http://localhost:${PORT} (заказ), http://localhost:${PORT}/status (выдача)`);
});