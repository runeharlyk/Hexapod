import { defineConfig } from 'vitest/config'
import { sveltekit } from '@sveltejs/kit/vite'
import EnvCaster from '@niku/vite-env-caster'
import { kit } from './kit.config.ts'

export default defineConfig({
  plugins: [sveltekit(kit), EnvCaster()],
  test: {
    globals: true,
    environment: 'jsdom',
    include: ['tests/unit/**/*.spec.ts'],
    setupFiles: ['tests/unit/setup.ts']
  }
})
