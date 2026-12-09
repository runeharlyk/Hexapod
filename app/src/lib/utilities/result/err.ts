export class Err<T, U> {
  #inner: T
  #exception?: U

  constructor(inner: T, exception?: U) {
    this.#inner = inner
    this.#exception = exception
  }

  get inner(): T {
    return this.#inner
  }

  get exception(): U | undefined {
    return this.#exception
  }

  isOk(): false {
    return false
  }

  isErr(): this is Err<T, U> {
    return true
  }

  static new<E, F>(inner: E, exception: F): Err<E, F> {
    return new Err<E, F>(inner, exception)
  }
}
