export type vector = { x: number; y: number }

export interface ControllerInput {
  left: vector
  right: vector
  height: number
  speed: number
  s1: number
  feetDistance: number
  stride: number
  holdHeading: boolean
  climb: boolean
}

export type GithubAsset = {
  name: string
  browser_download_url: string
}

export type GithubRelease = {
  name: string
  tag_name: string
  html_url: string
  published_at: string
  prerelease: boolean
  assets: GithubAsset[]
}

export type KnownNetworkItem = {
  ssid: string
  password: string
  static_ip_config: boolean
  local_ip?: string
  subnet_mask?: string
  gateway_ip?: string
  dns_ip_1?: string
  dns_ip_2?: string
}

export type DownloadOTA = {
  status: string
  progress: number
  error: string
}

export type IMU = {
  x: number
  y: number
  z: number
  heading: number
  altitude: number
  bmp_temp: number
  pressure: number
}
