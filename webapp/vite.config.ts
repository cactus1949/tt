import fs from 'node:fs'
import path from 'node:path'
import zlib from 'node:zlib'
import { defineConfig, type Plugin } from 'vite'
import react from '@vitejs/plugin-react'
import tailwindcss from '@tailwindcss/vite'

const isEsp32 = process.env.BUILD_TARGET === 'esp32'
const ESP32_DATA_DIR = path.resolve(__dirname, '../firmware/data')

function esp32GzipPlugin(): Plugin {
  return {
    name: 'esp32-littlefs-gzip',
    apply: 'build',
    closeBundle() {
      if (!isEsp32) return
      const outDir = ESP32_DATA_DIR
      let totalRaw = 0
      let totalGz = 0
      const walk = (dir: string) => {
        for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
          const full = path.join(dir, entry.name)
          if (entry.isDirectory()) {
            walk(full)
            continue
          }
          if (entry.name.endsWith('.gz') || entry.name === 'config.json') continue
          const raw = fs.readFileSync(full)
          const gz = zlib.gzipSync(raw, { level: 9 })
          totalRaw += raw.length
          totalGz += gz.length
          fs.writeFileSync(full + '.gz', gz)
          fs.unlinkSync(full)
        }
      }
      walk(outDir)
      const pct = ((totalGz / (1400 * 1024)) * 100).toFixed(1)
      console.log(
        `\n[ESP32 LittleFS] Gzipped bundle ready in firmware/data/: ` +
          `${(totalRaw / 1024).toFixed(1)} KB raw -> ${(totalGz / 1024).toFixed(1)} KB gz (${pct}% of 1.4 MB LittleFS)\n`,
      )
    },
  }
}

export default defineConfig({
  base: isEsp32 ? '/' : './',
  plugins: [react(), tailwindcss(), esp32GzipPlugin()],
  server: {
    proxy: {
      '/api': {
        target: process.env.WIFIRACK_URL || 'http://wifirack.local',
        changeOrigin: true,
      },
    },
  },
  build: {
    outDir: isEsp32 ? ESP32_DATA_DIR : path.resolve(__dirname, 'dist'),
    emptyOutDir: true,
    sourcemap: false,
    assetsInlineLimit: 0,
    rollupOptions: {
      output: {
        // ESP32 LittleFS 要求文件名简短（<=32 字符），固定短路径无长 hash
        entryFileNames: 'a/app.js',
        chunkFileNames: 'a/[name].js',
        assetFileNames: (assetInfo) => {
          const name = assetInfo.names?.[0] || assetInfo.name || 'asset'
          if (name.endsWith('.css')) return 'a/app.css'
          return 'a/[name][extname]'
        },
        manualChunks(id) {
          if (id.includes('node_modules/three')) return 'three'
          if (id.includes('node_modules/konsta')) return 'ui'
          if (id.includes('node_modules/react')) return 'react'
          return undefined
        },
      },
    },
  },
})
