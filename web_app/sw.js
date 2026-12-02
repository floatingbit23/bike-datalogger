/**
 * @file sw.js
 * @brief Cache-First Offline Service Worker for MotoLogger PWA.
 *
 * HOW IT WORKS:
 *   1. On first visit at home (with Wi-Fi on GitHub Pages HTTPS), the `install`
 *      event pre-caches every local HTML, CSS, JS, JSON, and icon file into the
 *      smartphone's Cache Storage.
 *   2. On the motorcycle with ZERO mobile coverage, the `fetch` listener intercepts
 *      same-origin asset requests and serves them instantaneously from local cache.
 */

const CACHE_NAME = 'motologger-pwa-v2';

// Every asset required for 100% offline operation (ZERO external CDNs)
const CORE_ASSETS = [
  './',
  './index.html',
  './style.css',
  './app.js',
  './manifest.json',
  './icons/icon.svg',
  './icons/icon-192.png',
  './icons/icon-512.png',
  './icons/icon-maskable-512.png'
];

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME).then((cache) => cache.addAll(CORE_ASSETS))
  );
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(
        keys
          .filter((key) => key !== CACHE_NAME)
          .map((oldKey) => caches.delete(oldKey))
      )
    )
  );
  self.clients.claim();
});

self.addEventListener('fetch', (event) => {
  // Ignore non-GET methods and any cross-origin / browser-extension requests
  if (event.request.method !== 'GET') {
    return;
  }
  const requestUrl = new URL(event.request.url);
  if (requestUrl.origin !== self.location.origin) {
    return;
  }

  event.respondWith(
    caches.match(event.request).then((cachedResponse) => {
      if (cachedResponse) {
        return cachedResponse;
      }

      return fetch(event.request)
        .then((networkResponse) => {
          if (
            networkResponse &&
            networkResponse.status === 200 &&
            networkResponse.type === 'basic'
          ) {
            const copy = networkResponse.clone();
            caches.open(CACHE_NAME).then((cache) => cache.put(event.request, copy));
          }
          return networkResponse;
        })
        .catch(() => {
          // Only serve index.html as an offline fallback for page navigations;
          // returning HTML for an icon/asset request breaks image decoding!
          if (event.request.mode === 'navigate') {
            return caches.match('./index.html').then(
              (fallback) => fallback || new Response('Offline', { status: 503 })
            );
          }
          return new Response('', { status: 503, statusText: 'Offline' });
        });
    })
  );
});
