<script lang="ts">
  import { Settings as SettingsIcon } from '#lib/components/icons/index.ts'
  import ChangedNote from '#lib/components/layout/ChangedNote.svelte'
  import Field from '#lib/components/layout/Field.svelte'
  import SettingsForm from '#lib/components/layout/SettingsForm.svelte'
  import { Settings } from '#lib/components/layout/settings.svelte.ts'
  import { topicSource } from '#lib/robot/settings-sources.ts'
  import { MappingSettings } from '#lib/platform_shared/api.ts'

  const settings = new Settings<MappingSettings>(
    topicSource(MappingSettings, {
      what: 'the mapping settings',
      saved: 'Mapping settings updated.',
      update: value => ({ mappingSettingsUpdate: value }),
      together: []
    })
  )

  const onOff = (value: unknown) => (value ? 'on' : 'off')
</script>

<SettingsForm title="Mapping settings" icon={SettingsIcon} {settings} rows={2}>
  {#snippet children(form, notes)}
    <Field
      label="Walk without the app"
      for="mapping-walk-without-app"
      hint="Off, the robot stops once it has heard nothing from the app for 2 s. On, it walks on to its goal without the app; the handheld still stops it."
    >
      <input
        id="mapping-walk-without-app"
        name="walkWithoutApp"
        type="checkbox"
        class="toggle"
        bind:checked={form.walkWithoutApp}
      />
      <ChangedNote {notes} field="walkWithoutApp" format={onOff} />
    </Field>
    <Field
      label="No open stairs here"
      for="mapping-no-open-stairs"
      hint="For a robot with a ground sensor. Off, it stops and looks to both sides before it walks on floor it has not seen, which takes four to five times as long, on floor it does not know yet. On, it walks straight on and can fall down a stair that it meets at a flat angle."
    >
      <input
        id="mapping-no-open-stairs"
        name="noOpenStairs"
        type="checkbox"
        class="toggle"
        bind:checked={form.noOpenStairs}
      />
      <ChangedNote {notes} field="noOpenStairs" format={onOff} />
    </Field>
  {/snippet}
</SettingsForm>
