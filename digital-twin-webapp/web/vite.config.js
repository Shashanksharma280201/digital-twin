import { defineConfig } from 'vite';

// dev: `npm run dev` proxies the live link and tiles to the Python server on :8090
const api = 'http://localhost:8090';
export default defineConfig({
  server: {
    port: 5173,
    proxy: {
      '/api': api,
      '/tiles': api,
      '/ws': { target: api.replace('http', 'ws'), ws: true },
    },
  },
  build: { target: 'es2022', chunkSizeWarningLimit: 1500 },
});
