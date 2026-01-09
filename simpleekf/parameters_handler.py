import typing
from rclpy.parameter import PARAMETER_SEPARATOR_STRING

class ParametersHandler:
    def __init__(self, node, defaults):

        self.target_node = node
        self.defaults = defaults

    def review_parameters(self):

        for item in self.defaults.keys():
            if item in self.target_node._parameters.keys():
                self.target_node.__setattr__(item, self.target_node.get_parameter(item).value)
                self.target_node.get_logger().info(
                    f"{item} is taken from config and setted with value {self.target_node.__getattribute__(item)}"
                )
            else:
                self.target_node.__setattr__(item, self.defaults[item])
                self.target_node.get_logger().info(
                    f"{item} is taken as default and setted with value {self.target_node.__getattribute__(item)}"
                )

    def retrieve_config(self):
        config = {}
        for param_name in sorted(self.target_node._parameters.keys()):
            pval = self.target_node.get_parameter(param_name).value
            self.insert_dict(config, param_name, pval)
        return config

    def insert_dict(
        self, dictionary: typing.Dict[str, typing.Any], key: str, value: str
    ) -> None:
        split = key.partition(PARAMETER_SEPARATOR_STRING)
        if split[0] == key and split[1] == "" and split[2] == "":
            dictionary[key] = value
        else:
            if not split[0] in dictionary:
                dictionary[split[0]] = {}
            self.target_node.insert_dict(dictionary[split[0]], split[2], value)
