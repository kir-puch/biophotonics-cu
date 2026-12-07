float normalize_between(float value, float min_possible, float max_possible) {
  value -= min_possible;
  value /= (max_possible - min_possible);
  return constrain(value, 0, 1);
}
float denormalize_between(float value_between_0_and_1, float min_possible, float max_possible) {
  float delta = max_possible - min_possible;
  return value_between_0_and_1 * delta + min_possible;
}
