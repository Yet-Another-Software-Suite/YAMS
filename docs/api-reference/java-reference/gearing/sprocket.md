# Sprocket

**Package:** `yams.core.gearing`\
**Javadoc:** [`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html)

[`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html) models a chain or belt drive stage. The API is identical to [`GearBox`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/GearBox.html). The distinction is semantic, reflecting the physical mechanism (toothed sprockets and chain vs. meshed gears).

***

## Constructors

```java
Sprocket(double... sprocketReductionStage)
Sprocket(String[] reductionStage)   // "IN:OUT" format
```

***

## Factory methods

| Method                                         | Description                                           |
| ---------------------------------------------- | ----------------------------------------------------- |
| [`static Sprocket fromStages(String... stages)`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html#fromStages%28java.lang.String...%29) | Creates from `"IN:OUT"` sprocket tooth count strings. |

***

## Methods

| Method                               | Returns    | Description                                                            |
| ------------------------------------ | ---------- | ---------------------------------------------------------------------- |
| [`getInputToOutputConversionFactor()`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html#getInputToOutputConversionFactor%28%29) | `double`   | Mechanism rotations per motor rotation (`OUT/IN`).                     |
| [`getOutputToInputConversionFactor()`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html#getOutputToInputConversionFactor%28%29) | `double`   | Motor rotations per mechanism rotation (`IN/OUT`).                     |
| [`times(double x)`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html#times%28double%29)                    | [`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html) | Multiplies reduction by `x`. Returns the same [`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html) for chaining. |
| [`div(double x)`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html#div%28double%29)                      | [`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html) | Divides reduction by `x`. Returns the same [`Sprocket`](https://javadocs.yassrobotics.com/yams/yams/core/gearing/Sprocket.html) for chaining.    |

***

## Example

A typical use:

```java
// 18T driving sprocket, 36T driven sprocket: 2:1 reduction
Sprocket s = Sprocket.fromStages("18:36");
```

***

## See also

* [GearBox](gearbox.md)
* [MechanismGearing](mechanism-gearing.md)
