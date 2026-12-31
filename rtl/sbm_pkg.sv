// SBM64 bus bundles shared by the SoC fabric. Valid/ready stay separate.
package sbm_pkg;

typedef struct packed
{
    logic [31:0] addr;
    logic [63:0] data;
    logic [7:0]  strb;
    logic [15:0] id;
    logic [7:0]  len;
    logic        write;
    logic        first;
    logic        last;
    logic [2:0]  btype;
    logic [2:0]  size;
} sbm_cmd_t;

typedef struct packed
{
    logic        write;
    logic [63:0] data;
    logic [1:0]  resp;
    logic [15:0] id;
    logic        last;
} sbm_rsp_t;

endpackage
