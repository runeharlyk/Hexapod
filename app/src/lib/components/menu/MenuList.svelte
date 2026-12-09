<script lang="ts">
  import type { IconComponent } from '#lib/components/icons/index.ts'
  import MenuList from './MenuList.svelte'
  type MenuItem = {
    title: string
    icon: IconComponent
    href?: string
    feature: boolean
    active?: boolean
    submenu?: MenuItem[]
  }

  interface Props {
    level: number
    menuItems: MenuItem[]
    select: (title: string) => void
    class?: string
  }

  let { level, menuItems, select, class: klass = '' }: Props = $props()

  const selectMenuItem = (title: string) => {
    select(title)
  }
</script>

<ul class={klass + ' menu w-full'}>
  {#each menuItems as menuItem (menuItem.title)}
    {#if menuItem.feature}
      <li>
        {#if menuItem.submenu}
          <details open={menuItem.submenu.some(subItem => subItem.active)}>
            <summary class="font-bold" class:text-lg={level === 0} class:text-base={level === 1}>
              <menuItem.icon class="h-6 w-6" />
              {menuItem.title}
            </summary>
            <div class="pl-4">
              <MenuList menuItems={menuItem.submenu} level={level + 1} {select} class={klass} />
            </div>
          </details>
        {:else}
          <a
            href={menuItem.href}
            class="font-bold"
            class:bg-base-100={menuItem.active}
            class:text-lg={level === 0}
            class:text-base={level === 1}
            onclick={() => selectMenuItem(menuItem.title)}
          >
            <menuItem.icon class="h-6 w-6" />
            {menuItem.title}
          </a>
        {/if}
      </li>
    {/if}
  {/each}
</ul>
