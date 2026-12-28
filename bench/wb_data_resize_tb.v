// SPDX-License-Identifier: ISC
// Direct byte-lane regression for the documented 32-bit to 8-bit resizer.
`timescale 1ns/1ps
`default_nettype none

module wb_data_resize_case
  #(parameter LITTLE = 0, parameter DEFAULT_ENDIAN = 0)
   (output reg done);

   reg [31:0] addr, wr_data;
   reg [3:0] sel;
   reg we, cyc, stb;
   reg [2:0] cti;
   reg [1:0] bte;
   reg [7:0] rd_byte;
   reg ack, err, rty;
   wire [31:0] dev_addr, host_data;
   wire [7:0] dev_data;
   wire dev_we, dev_cyc, dev_stb;
   wire [2:0] dev_cti;
   wire [1:0] dev_bte;
   wire host_ack, host_err, host_rty;

   // Deliberately omit the endian argument in the third configuration.
`define RESIZE_PORTS                            \
      .wbm_adr_i(addr), .wbm_dat_i(wr_data),     \
      .wbm_sel_i(sel), .wbm_we_i(we),           \
      .wbm_cyc_i(cyc), .wbm_stb_i(stb),         \
      .wbm_cti_i(cti), .wbm_bte_i(bte),         \
      .wbm_dat_o(host_data), .wbm_ack_o(host_ack), \
      .wbm_err_o(host_err), .wbm_rty_o(host_rty),  \
      .wbs_adr_o(dev_addr), .wbs_dat_o(dev_data), \
      .wbs_we_o(dev_we), .wbs_cyc_o(dev_cyc),    \
      .wbs_stb_o(dev_stb), .wbs_cti_o(dev_cti),  \
      .wbs_bte_o(dev_bte), .wbs_dat_i(rd_byte),  \
      .wbs_ack_i(ack), .wbs_err_i(err), .wbs_rty_i(rty)

   generate
      if (DEFAULT_ENDIAN) begin : gen_default
         wb_data_resize dut (`RESIZE_PORTS);
      end else if (LITTLE) begin : gen_little
         wb_data_resize #(.endian("little")) dut (`RESIZE_PORTS);
      end else begin : gen_big
         wb_data_resize #(.endian("big")) dut (`RESIZE_PORTS);
      end
   endgenerate
`undef RESIZE_PORTS

   integer lane, value, rw, response, phase, offset, cases, checks;
   reg [31:0] expected_addr, expected_read;
   reg [7:0] expected_write;

   initial begin
      done = 0;
      cases = 0;
      checks = 0;
      // Single active byte lane is the 8-bit slave access supported here.
      // Enumerate every byte value, lane, read/write and response selection.
      for (lane = 0; lane < 4; lane = lane + 1)
        for (value = 0; value < 256; value = value + 1)
          for (rw = 0; rw < 2; rw = rw + 1)
            for (response = 0; response < 4; response = response + 1) begin
               addr = (32'h9e3779b1 * value) + 4*lane + response;
               wr_data = 32'h6b9f17d3 ^ {4{value[7:0]}};
               sel = 4'b0001 << lane;
               we = (rw != 0);
               phase = (value + lane + response) % 3;
               cyc = (phase != 0);
               stb = (phase == 2);
               cti = value[2:0];
               bte = value[4:3];
               rd_byte = value[7:0];
               // Module-level independent response and request pass-through
               // checks, not a complete Wishbone bus transaction model.
               ack = (response == 1);
               err = (response == 2);
               rty = (response == 3);

               offset = LITTLE ? lane : 3 - lane;
               expected_addr = ((addr >> 2) << 2) + offset;
               expected_write = wr_data[lane*8+:8];
               expected_read = {24'b0, rd_byte} << (lane * 8);
               #1;
               if (dev_addr !== expected_addr)
                 $fatal(1, "LITTLE=%0d DEFAULT=%0d lane=%0d byte address mismatch",
                        LITTLE, DEFAULT_ENDIAN, lane);
               checks = checks + 1;
               if (dev_data !== expected_write)
                 $fatal(1, "LITTLE=%0d DEFAULT=%0d lane=%0d write byte mismatch",
                        LITTLE, DEFAULT_ENDIAN, lane);
               checks = checks + 1;
               if (host_data !== expected_read)
                 $fatal(1, "LITTLE=%0d DEFAULT=%0d lane=%0d read byte mismatch",
                        LITTLE, DEFAULT_ENDIAN, lane);
               checks = checks + 1;
               if ({dev_we,dev_cyc,dev_stb,dev_cti,dev_bte} !==
                   {we,cyc,stb,cti,bte})
                 $fatal(1, "LITTLE=%0d DEFAULT=%0d control mismatch",
                        LITTLE, DEFAULT_ENDIAN);
               checks = checks + 1;
               if ({host_ack,host_err,host_rty} !== {ack,err,rty})
                 $fatal(1, "LITTLE=%0d DEFAULT=%0d response mismatch",
                        LITTLE, DEFAULT_ENDIAN);
               checks = checks + 1;
               cases = cases + 1;
            end
      if (cases != 8192 || checks != 40960)
        $fatal(1, "Unexpected test count");
      $display("LITTLE=%0d DEFAULT=%0d cases=%0d checks=%0d",
               LITTLE, DEFAULT_ENDIAN, cases, checks);
      done = 1;
   end
endmodule

module wb_data_resize_tb;
   wire big_done, little_done, default_done;
   wb_data_resize_case big_endian(big_done);
   wb_data_resize_case #(.LITTLE(1)) little_endian(little_done);
   wb_data_resize_case #(.DEFAULT_ENDIAN(1)) default_endian(default_done);
   initial begin
      wait (big_done && little_done && default_done);
      $display("All wb_data_resize byte-lane checks passed");
      $finish;
   end
   initial begin
      #10000;
      $fatal(1, "wb_data_resize test timed out");
   end
endmodule
`default_nettype wire
