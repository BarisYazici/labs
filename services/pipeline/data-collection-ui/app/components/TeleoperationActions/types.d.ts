import type { SubmitOptions } from 'react-router'

type ButtonSeverity = 'primary' | 'positive' | 'warning' | 'negative' | 'default'

// Mirrors react-router's internal (unexported) JsonValue, so that `payload`
// stays structurally assignable to `SubmitTarget` in fetcher.submit().
type JsonPrimitive = string | number | boolean | null
type JsonValue = JsonPrimitive | { [x in string]: JsonValue } | JsonValue[]

type ButtonSpec = {
  label: string
  Icon: React.FunctionComponent<React.SVGProps<SVGSVGElement>>
  type: ButtonSeverity
} & (
  | {
      disabled: true
    }
  | {
      label: string
      Icon: React.FunctionComponent<React.SVGProps<SVGSVGElement>>
      disabled: false
      options: SubmitOptions
      payload: { [x in string]: JsonValue }
    }
)

type ButtonPlacement = 'left' | 'middle' | 'right'

type ButtonSet = {
  [x in ButtonPlacement]: ButtonSpec
}
