export class Ok<T> {
  #inner: T

  constructor(inner: T) {
    this.#inner = inner
  }

  get inner(): T {
    return this.#inner
  }

  isOk(): this is Ok<T> {
    return true
  }

  isErr(): false {
    return false
  }

  static new<T>(inner: T): Ok<T> {
    return new Ok<T>(inner)
  }

  static void(): Ok<void> {
    return new Ok(undefined)
  }
}
