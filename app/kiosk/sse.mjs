// Шина SSE-событий и наблюдатель за каталогом ingredients/.

import { watch } from 'node:fs';
import { INGREDIENTS_DIR } from './store.mjs';

const clients = new Set();

export function addClient(res) {
  res.writeHead(200, {
    'Content-Type': 'text/event-stream',
    'Cache-Control': 'no-cache',
    Connection: 'keep-alive',
  });
  res.write('\n');
  clients.add(res);
  res.on('close', () => clients.delete(res));
}

export function broadcast(event, data) {
  const payload = `event: ${event}\ndata: ${JSON.stringify(data)}\n\n`;
  for (const res of clients) res.write(payload);
}

// Внешние правки файлов ингредиентов (например, вручную пополнили склад)
// тоже должны дойти до терминалов.
export function watchIngredients() {
  watch(INGREDIENTS_DIR, { persistent: false }, () => broadcast('drinks_updated', null));
}