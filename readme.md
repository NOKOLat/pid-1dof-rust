## PID_1DoF

1軸のPID制御器を扱う Rust 実装です。

目標値と測定値、経過時間 `dt` を受け取り、比例・積分・微分の各項を使った制御量を返します。

## サンプルコード

```rust
mod pid;
use pid::PID_1DoF;

fn main() {
    let mut pid = PID_1DoF::new(1.0, 0.2, 0.01);

    let setpoint = 1.0;
    let mut measurement = 0.0;

    for _ in 0..10 {
        let dt = 0.1;
        let output = pid.update(setpoint, measurement, dt);

        // 出力を使って、対象の値を少しずつ近づける想定です。
        measurement += output * 0.1;

        println!("output: {output}, measurement: {measurement}");
    }

    println!("elapsed_time: {}", pid.elapsed_time());
    println!("last_output: {}", pid.get_result());

    pid.reset();
}
```

## 仕様

`PID_1DoF::new(kp, ki, kd)` でゲインを指定して初期化します。

```rust
use pid::PID_1DoF;

let pid = PID_1DoF::new(1.0, 0.1, 0.01);
```

### `update`

```rust
let output = pid.update(setpoint, measurement, dt);
```

- `setpoint` は目標値です。
- `measurement` は現在値です。
- `dt` は前回更新からの経過時間です。
- 戻り値は PID の出力です。
- `dt` が負のときは 0.0 として扱います。

### `get_result`

```rust
let output = pid.get_result();
```

- 直近の `update` 結果を取得します。

### `elapsed_time`

```rust
let elapsed_time = pid.elapsed_time();
```

- `update` で加算された経過時間を取得します。

### `set_gains`

```rust
pid.set_gains(1.5, 0.3, 0.02);
```

- 実行中にゲインを変更できます。

### `reset`

```rust
pid.reset();
```

- 積分値、前回誤差、経過時間、直近出力を初期化します。

## テスト

```bash
cargo test
```

テストでは、比例・積分・微分の各項が期待通りに動作することと、`reset()` で状態が初期化されることを確認しています。