sum_cw = 0
sum_cs = 0
sum_cc = 0

with open("beta_5_log.txt", 'r') as file_open:
    file_lines = file_open.readlines()

#with open("final_3_log.txt", 'r') as file_open:
#    file_lines = file_open.readlines()

num_line = len(file_lines)

for line in file_lines:
    line_items = line.split(" ")

    #print(line_items)

    if len(line_items) < 6:
        continue

    if line_items[5] == "Cw":
        sum_cw += float(line_items[11])

    if line_items[5] == "Cs":
        sum_cs += float(line_items[11])

    if line_items[5] == "Cc":
        sum_cc += float(line_items[11])

print(f"Sum Cw : {sum_cw}")
print(f"Sum Cs : {sum_cs}")
print(f"Sum Cc : {sum_cc}")
