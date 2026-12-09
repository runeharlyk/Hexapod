<script lang="ts">
  import { get } from 'svelte/store'
  import { modals } from 'svelte-modals'
  import ConfirmDialog from '#lib/components/ConfirmDialog.svelte'
  import { Cancel, Check } from '#lib/components/icons/index.ts'
  import { notifications } from '#lib/components/toasts/notifications.ts'
  import type { Animation } from '#lib/platform_shared/animation.ts'
  import type { DraftRef } from '#lib/animation/library.ts'
  import { editor, engineReady } from '#lib/stores/animation-editor.ts'
  import Library from './Library.svelte'
  import Editor from './Editor.svelte'

  let view = $state<'library' | 'editor'>('library')

  const replaceDocument = (a: Animation | null, draft?: DraftRef) => {
    const error = a ? editor.open(a, draft) : (editor.newDocument(), null)
    if (error) notifications.error(`Cannot open ${a?.name}: ${error}`, 5000)
    else view = 'editor'
  }

  // Both views open documents into the one editor, so unsaved edits are confirmed here.
  const openDocument = (a: Animation | null, draft?: DraftRef) => {
    if (!get(editor).dirty) return replaceDocument(a, draft)
    modals.open(ConfirmDialog, {
      title: 'Discard changes',
      message: `${get(editor).document.name} has unsaved changes. Discard them?`,
      labels: {
        cancel: { label: 'Keep', icon: Cancel },
        confirm: { label: 'Discard', icon: Check }
      },
      onConfirm: () => {
        modals.close()
        replaceDocument(a, draft)
      }
    })
  }

  // Unsaved edits normally survive a reload through the autosave; only a refused one asks.
  const guardUnload = (e: BeforeUnloadEvent) => {
    if (!get(editor).dirty || get(editor.autosaved)) return
    e.preventDefault()
    // Older Chromium and Safari prompt only when returnValue is set.
    e.returnValue = ''
  }
</script>

<svelte:window onbeforeunload={guardUnload} />

<div class="mx-0 my-1 flex flex-col space-y-4 sm:mx-8 sm:my-8">
  <div role="tablist" class="tabs tabs-box self-start">
    <button
      role="tab"
      class="tab"
      class:tab-active={view === 'library'}
      onclick={() => (view = 'library')}
    >
      Library
    </button>
    <button
      role="tab"
      class="tab"
      class:tab-active={view === 'editor'}
      onclick={() => (view = 'editor')}
    >
      Editor
    </button>
  </div>
  {#if view === 'library'}
    <Library onEdit={openDocument} />
  {:else}
    {#await engineReady}
      <span class="loading loading-spinner"></span>
    {:then}
      <Editor onOpen={openDocument} />
    {:catch error}
      <div role="alert" class="alert alert-error">The animation preview did not load: {error}</div>
    {/await}
  {/if}
</div>
