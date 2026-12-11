# 9 loads at most with the other outputs too: the limit does not depend on the output type.
replace 'SERIAL_OUTPUT_TYPE = SerialOutputType::IoT' 'SERIAL_OUTPUT_TYPE = SerialOutputType::JSON'
loads 10 'Load::local(3), Load::local(5), Load::local(6), Load::local(7), Load::local(8), Load::local(9), Load::local(10), Load::local(11), Load::local(12), Load::local(13)'
expect='9 dump loads at most'
