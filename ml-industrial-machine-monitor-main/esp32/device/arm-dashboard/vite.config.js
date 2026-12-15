import react from '@vitejs/plugin-react'
import { defineConfig, loadEnv } from 'vite'

// The page calls /api/... on its own origin.
//  - npm run dev / npm run preview: Vite forwards /api to Node-RED (no CORS needed).
//    Node-RED address: NODE_RED_URL in .env, default http://127.0.0.1:1880
//  - npm run build: dist/ can also be served by Node-RED itself (see README).
// host: true -> phones on the same Wi-Fi can open http://<laptop-ip>:5173
export default defineConfig(({ mode }) => {
  const env = loadEnv(mode, process.cwd(), '')
  const target = env.NODE_RED_URL || 'http://127.0.0.1:1880'
  const proxy = { '/api': { target, changeOrigin: true } }
  return {
    plugins: [react()],
    base: './',
    server: { host: true, port: 5173, proxy },
    preview: { host: true, port: 4173, proxy },
  }
})
