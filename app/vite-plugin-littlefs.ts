import type { BuildEnvironmentOptions, Plugin } from 'vite'

const FILE_NAME_PATTERNS = ['assetFileNames', 'chunkFileNames', 'entryFileNames'] as const

const unhash = (build: BuildEnvironmentOptions | undefined) => {
  const output = build?.rolldownOptions?.output
  const options = Array.isArray(output) ? output[0] : output
  if (!options) return
  for (const key of FILE_NAME_PATTERNS) {
    const pattern = options[key]
    if (typeof pattern === 'string') options[key] = pattern.replace('.[hash]', '')
  }
}

export default function viteLittleFS(): Plugin[] {
  return [
    {
      name: 'vite-plugin-littlefs',
      enforce: 'post',
      apply: 'build',

      // SvelteKit names the assets in the shared build options and the entry in the client environment's.
      config(config) {
        unhash(config.build)
        unhash(config.environments?.client?.build)
      }
    }
  ]
}
