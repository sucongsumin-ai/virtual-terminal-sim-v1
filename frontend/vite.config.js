import { readFileSync } from 'node:fs';
import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

export default defineConfig({
  plugins: [
    react(),
    {
      name: 'vts-umr-model',
      apply: 'build',
      generateBundle() {
        // FastAPI serves production files under /assets.
        this.emitFile({
          type: 'asset',
          fileName: 'assets/umr_chassis.glb',
          source: readFileSync(new URL('./public/models/umr_chassis.glb', import.meta.url)),
        });
      },
    },
  ],
  build: {
    rollupOptions: {
      output: {
        manualChunks: { three: ['three'] },
      },
    },
  },
  server: {
    port: 5173,
    proxy: {
      '/api': {
        target: 'http://127.0.0.1:8000',
        changeOrigin: true,
      },
      '/ws': {
        target: 'ws://127.0.0.1:8000',
        ws: true,
      },
    },
  },
});
