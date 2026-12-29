import { defineConfig } from 'vite';
import vue from '@vitejs/plugin-vue';
export default defineConfig({
  plugins: [vue()], base: '/studio/',
  server: { proxy: { '/api': { target: 'http://127.0.0.1:18090' } } },
  build: { outDir: '../static/studio', emptyOutDir: true, sourcemap: false },
});
