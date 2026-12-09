import adapter from '@sveltejs/adapter-static'
import type { Config } from '@sveltejs/kit/vite'

const basePath = (process.env.BASE_PATH ?? '') as '' | `/${string}`
// The robot serves the embedded build over plain http, where a service worker has nothing to add
// and would only pin the robot's own pages to a stale cache.
const servedFromRobot = process.env.VITE_USE_HOST_NAME === 'true'

export const kit: Config = {
  adapter: adapter({
    pages: 'build',
    assets: 'build',
    fallback: 'index.html',
    precompress: false,
    strict: true
  }),
  output: {
    // The firmware serves the embedded build, where one bundle keeps the file list short; the
    // hosted app splits so each page loads its code when it is first opened.
    bundleStrategy: servedFromRobot ? 'single' : 'split'
  },
  paths: {
    base: basePath
  },
  serviceWorker: {
    register: !servedFromRobot
  },
  // Nothing reads `updated`, and a poll would reach the robot when it serves the app.
  version: { pollInterval: 0 }
}
